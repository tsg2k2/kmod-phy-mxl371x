// SPDX-License-Identifier: GPL-2.0+
/*
 * Driver for MaxLinear MXL371x MoCA 2.5 PHYs
 *
 * Copyright (c) 2025 Kenneth Kasilag <kenneth@kasilag.me>
 *
 */

#include <linux/module.h>
#include <linux/version.h>
#include <linux/phy.h>
#include <linux/firmware.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/nvmem-consumer.h>
#include <linux/property.h>
#include <linux/netdevice.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/hwmon.h>
#include <linux/random.h>
#include <linux/elf.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/timekeeping.h>
#include <linux/minmax.h>
#include <linux/unaligned.h>

#include "mxl371x_packer.h"

/* MaxLinear OUI and PHY IDs */
#define MXL371X_OUI			0x0243E000
#define MXL371X_OUI_MASK		0xFFFFF000

#define MXL3710_PHY_ID			0x02434770
#define MXL3711_PHY_ID			0x02434771

/* Firmware files */
#define MXL371X_FW_LEUCADIA		"ccpu.elf.leucadia"
#define MXL371X_FW_CARDIFF		"ccpu.elf.cardiff"
#define MXL371X_MAX_FW_SIZE		(4 * 1024 * 1024)

/* MoCA SoC Chip Types */
#define MXL_MOCA_SOC_TYPE_LEUCADIA	0
#define MXL_MOCA_SOC_TYPE_CARDIFF	1

/* Standard PHY Registers */
#define MXL371X_BMCR			0x00
#define MXL371X_BMSR			0x01
#define MXL371X_PAGE_SELECT		0x1f

/* System Resource Engine (SRE) Registers */
#define SRE_PRODUCT_FAMILY_ID		0x08200000
#define SRE_DEVICE_ID			0x08200004
#define SRE_REVISION_ID_OFFSET		16
#define SRE_CPU_SRC_SEL_CSR		0x08200010

/* Temperature Sensor Registers */
#define MXL371X_TSENS_CTRL_REG		0x08200200
#define MXL371X_TSENS_DATA_REG		0x08200204
#define MXL371X_RADIO_TSENS_REG1	0x0c14c110
#define MXL371X_RADIO_TSENS_REG2	0x0c14c100
#define MXL371X_RADIO_TSENS_REG3	0x0c14c108

/* Temperature calculation constants */
#define MXL371X_TSENS_COEFF_A		1338680
#define MXL371X_TSENS_COEFF_B		277770
#define MXL371X_TSENS_RSSI_MAX		524288
/* Die temperatures outside this (millidegrees) are a bad sample, not a reading */
#define MXL371X_TEMP_MIN		(-40000)
#define MXL371X_TEMP_MAX		150000

/* Firmware Status */
#define MXL371X_FW_STATUS_REG		0x08200100
#define MXL371X_FW_LOADED		BIT(0)
#define MXL371X_FW_RUNNING		BIT(1)
#define MXL371X_FW_ERROR		BIT(2)

/*
 * Mailbox boot handshake: the host writes a request magic to HOST_MBOX and a
 * *running* SoC firmware echoes an ack magic.  This is the reliable "is the
 * CPU alive" test -- FW_STATUS_REG above is not a dependable running indicator
 * on this part.
 */
#define MXL371X_HOST_MBOX		0x0c4003a0
#define MXL371X_MBOX_REQ		0x11223344
#define MXL371X_MBOX_ACK		0x55667788	/* hosted boot */
#define MXL371X_MBOX_ACK2		0xaabbccdd	/* nohost boot */
/*
 * Leucadia "boot kick": for socType 0x3710 the host writes 0 here (after the
 * request magic) to release the comms-CPU so it starts executing the
 * downloaded image and begins answering on HOST_MBOX.  This is the step that
 * actually starts the firmware -- the HW/SW resets only prepare for download.
 */
#define MXL371X_BOOT_KICK_REG		0x0c107804
/*
 * Second Leucadia boot register: the host writes 0xa here right after
 * BOOT_KICK_REG to release the comms-CPU.  (For non-Leucadia parts this is a
 * read-modify-write clearing bit0; for 0x3710 the value is the constant 0xa.)
 */
#define MXL371X_BOOT_RUN_REG		0x0c107004
#define MXL371X_BOOT_RUN_VAL		0x0000000a

/*
 * Mailbox command protocol.  After the boot
 * handshake the firmware publishes a layout word at HOST_MBOX+4 describing the
 * command/response region.  All addresses are derived from it:
 *   cmd-id    @ HOST_MBOX+8   (low16 = cmd id, high16 = cmd length in bytes)
 *   cmd-start @ HOST_MBOX+12  (command payload words)
 *   rsp-res   @ (layout>>16)+HOST_MBOX  (low16 = status, high16 = rsp length)
 *   rsp-start = 8-byte-aligned-up(rsp-res + 4)
 * To send: write payload -> cmd-start, write cmd-id word, ring the doorbell,
 * then poll rsp-res until status != 0.  Response status: 1 = success,
 * 2 = unknown command, 0xffff = bus error, 0 = not ready yet.
 */
#define MXL371X_MBOX_LAYOUT_REG		0x0c4003a4
#define MXL371X_MBOX_CMDID_REG		0x0c4003a8
#define MXL371X_MBOX_CMDSTART_REG	0x0c4003ac
/*
 * Doorbell that wakes the SoC after a command is published.  This value is
 * correct for every MDIO-attached part this driver handles (Leucadia and
 * Cardiff are both 0x37xx socTypes).  The alternate 0x0c100870 doorbell
 * applies only to socType 0x27, a PCIe-attached variant not driven over this
 * MDIO interface.
 */
#define MXL371X_MBOX_DOORBELL_REG	0x0c107070
#define MXL371X_MBOX_DOORBELL_VAL	0x00002000

#define MXL371X_MBOX_RSP_NONE		0x0000	/* SoC has not answered yet */
#define MXL371X_MBOX_RSP_OK		0x0001
#define MXL371X_MBOX_RSP_UNKNOWN_CMD	0x0002
#define MXL371X_MBOX_RSP_BUS_ERR	0xffff
/*
 * Mailbox response poll budgets (x10ms).  Boot/config commands can take
 * several seconds, so they get the long budget; the periodic status poll uses
 * a shorter one and simply retries next cycle.
 */
#define MXL371X_MBOX_POLL_STATUS	200	/* 2s  */
#define MXL371X_MBOX_POLL_BOOT		800	/* 8s */

/* SoC command ids (32-bit driver id; low 16 bits go on the wire). */
#define MXL_MOCA_CMD_GET_IMAGE_INFO	0x1010002
#define MXL_MOCA_IMAGE_INFO_RSP_LEN	0x50	/* bytes; socVerStr at +0x38 */

/*
 * Status-poll commands used by the periodic monitor.  All are zero-payload and
 * need no configuration.  Response fields are plain 32-bit values (only the
 * version string needs byte-swapping).
 */
#define MXL_MOCA_CMD_GET_SOC_STATUS	0x1010001
#define MXL_MOCA_SOC_STATUS_RSP_LEN	0x18
#define MXL_MOCA_SOC_STATUS_OFF_STATUS	0x00	/* 1 = healthy */
#define MXL_MOCA_SOC_STATUS_OFF_FATAL	0x04

/* GET_LOCAL_INFO response layout (byte offsets within the response) */
#define MXL_MOCA_CMD_GET_LOCAL_INFO	0x1010015
#define MXL_MOCA_LOCAL_INFO_RSP_LEN	0x74
#define MXL_MOCA_LI_OFF_NODE_ID		0x00
#define MXL_MOCA_LI_OFF_NC_NODE_ID	0x04
#define MXL_MOCA_LI_OFF_LINKSTATUS	0x14	/* 1 = MoCA link up */
#define MXL_MOCA_LI_OFF_ADM		0x18	/* admission status */
#define MXL_MOCA_LI_OFF_NETSTATE	0x24
#define MXL_MOCA_LI_OFF_RESETCNT	0x28	/* link resets since boot */
#define MXL_MOCA_LI_OFF_MOCAVER		0x2c
#define MXL_MOCA_LI_OFF_ACTIVEMASK	0x30
#define MXL_MOCA_LI_OFF_REQSTATUS	0x6c
#define MXL_MOCA_REQ_PRIVACY		BIT(2)	/* the coax password changed */

#define MXL_MOCA_CMD_GET_LOF		0x1010024
#define MXL_MOCA_LOF_RSP_LEN		0x08
#define MXL_MOCA_LOF_OFF_LOF		0x04

/*
 * Per-node network info (GetNetInfo).  Payload = node index; the response
 * carries that node's identity -- its GUID (eMacAddr hi/lo) and MoCA version --
 * for every node on the coax, including remote peers.  This is what lets the
 * router enumerate the other adapters by their stable GUID regardless of IP.
 *
 * Adapter web UIs expose the same data as bank-0 param 0x16, and on this SoC the
 * web param id IS the mailbox command's low 16 bits (0x15=GetLocalInfo,
 * 0x1d=GetFmrInfo, 0x24=GetLof), so 0x16 == GetNetInfo.
 *
 * GUID/version offsets are taken from that web decode (netInfo[4]&0xff =
 * version).  The GUID offset still wants one on-silicon confirmation: the self
 * row cross-checks it for free (GetNetInfo GUID for our own node must equal the
 * configured GUID).  A wrong offset only blanks the guid (it is sanity-filtered
 * to a plausible unicast MAC), so it can never publish garbage or misbehave.
 */
#define MXL_MOCA_CMD_GET_NET_INFO	0x1010016
#define MXL_MOCA_NET_INFO_RSP_LEN	0x60
#define MXL_MOCA_NI_OFF_GUID_HI		0x00	/* eMacAddrHi */
#define MXL_MOCA_NI_OFF_GUID_LO		0x04	/* eMacAddrLo (top 16 bits used) */
#define MXL_MOCA_NI_OFF_MOCAVER		0x10	/* &0xff (netInfo word 4) */

/*
 * Issue a MoCA reset to remote node(s) over the L2ME management plane (the
 * standard way to manage other adapters on the coax -- no IP needed).  Request
 * is three LE words {LOF(MHz), nodemask, delay_seconds}; the SoC then emits the
 * L2ME reset to every node selected in the bitmask.  Response word0 is the
 * MoCA-reset result code: 1 or 2 = accepted, anything else = failure.
 */
#define MXL_MOCA_CMD_ISSUE_RESET	0x1010055
#define MXL_MOCA_RESET_REQ_LEN		0x0c	/* {lof, nodemask, seconds} */
#define MXL_MOCA_RESET_RSP_LEN		0x8c	/* 140 bytes */
#define MXL_MOCA_RESET_OK1		1
#define MXL_MOCA_RESET_OK2		2

/*
 * Generic L2ME/MoCA command passthrough (moca_cmd sysfs).  The SoC mailbox is
 * the same transport every get/set in the firmware API uses, so a
 * raw "<cmdid> [words...]" -> response channel exposes them all to a management
 * tool.  Known command ids (req/resp bytes), for reference:
 *   0x1010009 get beacon power (0/8)      0x1010008 set beacon power (8/4)
 *   0x1010020 get tx power (12/0x13c)     0x1010067 set/get tx-power var (12/4)
 *   0x1010022 per-node PHY (4/0x14)       0x1010056 L2ME stats (4/0x10)
 *   0x1010030 sleep (4/8)                 0x1010031 wake (0/8)
 *   0x1010055 issue MoCA reset (12/0x8c)  0x1010016 per-node net info
 */
#define MXL_MOCA_CMD_REQ_WORDS		64	/* request: cmdid + payload */
#define MXL_MOCA_CMD_RSP_WORDS		512	/* response (covers the 1616B data-stats) */

/*
 * Per-link PHY-rate (FMR) report.  The coax PHY rate is per-peer, asymmetric
 * and dynamic (~3.5 Gbps for MoCA 2.5) -- it is reported via sysfs / ethtool
 * -S, NOT as the (fixed) Ethernet interface speed.  Payload = [node_bitmask,
 * table_type]; table 2 carries the rates.  The response is BIG-ENDIAN within
 * each word: [0]=status, [1]=active node mask, [0x08..0x28) node-list (node,
 * flag byte pairs, 0xff-terminated), [0x28]+ a per-node block.  Each type-2
 * link entry is cp(u8) pad(u8) nbits(be16) pad(be16); a per-node trailer of
 * u8 + be16 + u8 defTableNum + defTableNum*8 bytes follows the 16 links.
 * Rate(Mbps) = nbits*1200 / ((cp+138)*52).
 */
#define MXL_MOCA_CMD_GET_FMR_INFO	0x101001d
#define MXL_MOCA_FMR_RSP_LEN		0x1a0	/* 416 bytes */
#define MXL_MOCA_FMR_TYPE_DETAILED	2
#define MXL_MOCA_FMR_NODELIST_OFF	0x08
#define MXL_MOCA_FMR_DATA_OFF		0x28
#define MXL_MOCA_RATES_MAX_AGE		(60 * HZ)
#define MXL_MOCA_MAX_NODES		16

/*
 * Boot-config sequence: four parameter payloads followed by InitStart.  The
 * payloads are packed at runtime (mxl371x_packer) from the per-board config
 * blobs; InitParamV2 carries the per-device GUID.  InitStart then admits the
 * node to the network.
 */
#define MXL_MOCA_CMD_INIT_PARAM_V2	0x1010004
#define MXL_MOCA_CMD_RLAPM_V2		0x1010005
#define MXL_MOCA_CMD_SAPM_V2		0x1010006
#define MXL_MOCA_CMD_INIT_PARAM_V25	0x101000a
#define MXL_MOCA_CMD_INIT_START		0x1010007
#define MXL_MOCA_INIT_START_RSP_LEN	0x10

/*
 * Editable clink.bin byte offsets (a subset of the config that is safe to
 * change at runtime).  A moca_cfg_* sysfs write patches the in-RAM clink copy
 * here, then the boot config is repacked and re-sent to re-admit the node.
 */
#define MXL_CLINK_OFF_NCSEARCH		0x024	/* bit5 = preferred NC, bits3-4 = net search */
#define MXL_CLINK_NC_BIT		BIT(5)
#define MXL_CLINK_NETSEARCH_MASK	(BIT(3) | BIT(4))
#define MXL_CLINK_NETSEARCH_SHIFT	3
#define MXL_CLINK_OFF_SECMODE		0x027	/* u8: 0x00 off / 0xff on */
#define MXL_CLINK_OFF_LOF		0x0c8	/* u16 LE: last operating freq (MHz) */
#define MXL_CLINK_OFF_FREQBAND		0x0cb	/* u8: frequency band bitmask */
#define MXL_CLINK_OFF_BEACONPWR		0x22c	/* u8: beacon TX power */
#define MXL_CLINK_OFF_MAXPWR		0x22d	/* u8: max TX power */
/*
 * MoCA privacy password: 8 per-band slots at clink[0x28], stride 0x12, up to
 * 17 ASCII digits each, written identically to every band.  Only meaningful
 * when security_mode is enabled, and every node must match.
 */
#define MXL_CLINK_OFF_PASSWORD		0x028
#define MXL_CLINK_PWD_STRIDE		0x12
#define MXL_CLINK_PWD_BANDS		8
#define MXL_CLINK_PWD_MAXLEN		17
/* Enhanced-privacy password: a single 0x40-byte, zero-padded field. */
#define MXL_CLINK_OFF_ENHPWD		0x285
#define MXL_CLINK_ENHPWD_LEN		0x40
/* Enhanced-privacy mode (0-7) and the network name (up to 0x20 ASCII bytes). */
#define MXL_CLINK_OFF_ENHPRIVMODE	0x284
#define MXL_CLINK_ENHPRIVMODE_MAX	7
#define MXL_CLINK_OFF_NETNAME		0x2d4
#define MXL_CLINK_NETNAME_LEN		0x20

/* Apply staged config by re-initialising the SoC (defined after load_firmware). */
static int mxl371x_reinit(struct phy_device *phydev);
static int mxl371x_config_sgmii(struct phy_device *phydev);

/*
 * MDIO indirect SoC-memory access window (Clause-22 registers):
 *   0x1b cmd/status, 0x1c/0x1d address hi/lo, 0x1e/0x1f data hi/lo.
 * Every access is: wait-ready -> set address -> issue command -> wait-ready.
 */
#define MXL371X_MDIO_CMD		0x1b	/* command / status */
#define MXL371X_MDIO_ADDR_HI		0x1c
#define MXL371X_MDIO_ADDR_LO		0x1d
#define MXL371X_MDIO_DATA_HI		0x1e
#define MXL371X_MDIO_DATA_LO		0x1f

#define MXL371X_CMD_STATUS_MASK		0xff	/* ready when 0; 0xff = error */
#define MXL371X_CMD_WRITE		0x1
#define MXL371X_CMD_READ		0x2
#define MXL371X_CMD_TURBO_WRITE		0x5	/* auto-increment write */
#define MXL371X_CMD_TURBO_READ		0x6	/* auto-increment read */
#define MXL371X_CMD_CLOSE		0x0
#define MXL371X_CMD_READY_RETRIES	1000

/* SoC reset + firmware load window (Leucadia software-reset path). */
#define MXL371X_SOC_SWRESET_REG		0x0c106030
#define MXL371X_SOC_SWRESET_VAL		0x40000000
#define MXL371X_SOC_SWRESET_DONE_REG	0x0c106034	/* reads 0x80000000 when reset took */
#define MXL371X_SOC_SWRESET_DONE_VAL	0x80000000
#define MXL371X_FW_LOAD_BASE		0x0c400000
#define MXL371X_FW_LOAD_MASK		0x003fffff
#define MXL371X_FW_CHUNK_BYTES		4096

/* SGMII/HSGMII Configuration */
#define MXL371X_SGMII_CTRL		0xa000
#define MXL371X_SGMII_MODE_MASK		0xff
#define MXL371X_SGMII_MODE_SGMII	0x02
#define MXL371X_SGMII_MODE_HSGMII	0x03
#define MXL371X_SGMII_MODE_1000BASE_X	0x04

/* MoCA Statistics Registers */
#define MOCA_STATS_BASE			0x0c000000
#define MOCA_STATS_TX_TOTAL_PKTS	(MOCA_STATS_BASE + 0x00)
#define MOCA_STATS_TX_TOTAL_BYTES	(MOCA_STATS_BASE + 0x08)
#define MOCA_STATS_TX_DROPPED_PKTS	(MOCA_STATS_BASE + 0x10)
#define MOCA_STATS_TX_BCAST_PKTS	(MOCA_STATS_BASE + 0x18)
#define MOCA_STATS_TX_MCAST_PKTS	(MOCA_STATS_BASE + 0x20)
#define MOCA_STATS_RX_TOTAL_PKTS	(MOCA_STATS_BASE + 0x28)
#define MOCA_STATS_RX_TOTAL_BYTES	(MOCA_STATS_BASE + 0x30)
#define MOCA_STATS_RX_DROPPED_PKTS	(MOCA_STATS_BASE + 0x38)
#define MOCA_STATS_RX_ERROR_PKTS	(MOCA_STATS_BASE + 0x40)

/* MoCA Link Status */
#define MOCA_LINK_STATUS_REG		0x0c100000
#define MOCA_LINK_STATUS_MASK		0x07
#define MOCA_LINK_PHY_RATE_REG		0x0c100004
#define MOCA_LINK_MOCA_VER_REG		0x0c100008
#define MOCA_LINK_NODE_ID_REG		0x0c10000c
#define MOCA_LINK_NC_NODE_ID_REG	0x0c100010
#define MOCA_LINK_LOF_REG		0x0c100014
#define MOCA_LINK_NETWORK_STATE_REG	0x0c100018
#define MOCA_LINK_ACTIVE_NODES_REG	0x0c10001c

/* MoCA Link States */
#define MOCA_LINK_DOWN			0
#define MOCA_LINK_UP			1
#define MOCA_LINK_SCANNING		2

/* MoCA Version */
#define MOCA_VER_1_1			0x11
#define MOCA_VER_2_0			0x20
#define MOCA_VER_2_5			0x25

/* MoCA Network States */
#define MOCA_NET_STATE_IDLE		0
#define MOCA_NET_STATE_SEARCHING	1
#define MOCA_NET_STATE_NETWORK_MODE	2

/* MoCA MAC Address Registers (GUID) */
#define MOCA_MAC_ADDR_HI		0x0c100020
#define MOCA_MAC_ADDR_LO		0x0c100024

/* Privacy/Security Status */
#define MOCA_SECURITY_STATUS_REG	0x0c100200
#define MOCA_SECURITY_ENABLED		BIT(0)

/*
 * A value an attribute reads from the SoC, kept for a short while.  These
 * attributes are world-readable (monitoring tools run unprivileged), and
 * without this every read is one or more mailbox commands, as fast as any
 * local user cares to read.
 */
struct mxl371x_cached {
	unsigned long stamp;	/* jiffies of the read, 0 = never */
	int err;		/* what the read returned, when it failed */
};

#define MXL_MOCA_ATTR_MAX_AGE	HZ
#define MXL_MOCA_LQ_MAX_AGE	(3 * HZ)	/* up to 150 commands a read */
#define MXL_MPS_REPORT_LEN	132

struct mxl371x_priv {
	struct phy_device *phydev;	/* back-pointer for the stats workqueue */
	bool fw_loaded;
	int backhaul_speed;		/* fixed SGMII/HSGMII rate (SPEED_*) */
	u32 soc_chip_type;
	u32 device_id;
	u32 revision_id;
	u32 link_status;
	u32 moca_version;
	u32 phy_rate;			/* headline coax PHY rate (Mbps): TX to NC */
	u16 phy_rate_tx[MXL_MOCA_MAX_NODES];	/* our node -> peer (Mbps) */
	u16 phy_rate_rx[MXL_MOCA_MAX_NODES];	/* peer -> our node (Mbps) */
	u32 node_id;
	u32 nc_node_id;
	u32 lof;
	u32 network_state;
	u32 active_nodes;
	/* Per-node census (GetNetInfo), indexed by MoCA node id. */
	u8 node_guid[MXL_MOCA_MAX_NODES][ETH_ALEN];
	bool node_guid_valid[MXL_MOCA_MAX_NODES];
	u8 node_moca_ver[MXL_MOCA_MAX_NODES];
	/* Last response from the generic moca_cmd L2ME passthrough. */
	struct mutex cmd_lock;
	u32 cmd_rsp[MXL_MOCA_CMD_RSP_WORDS];
	int cmd_rsp_bytes;
	/* SoC health monitor (GET_SOC_STATUS) */
	bool soc_healthy;
	int soc_fail_count;
	int mbox_fail_count;
	u32 adm_status;
	u32 link_resets;
	/* Coax link bookkeeping the firmware does not keep (boottime seconds). */
	time64_t link_up_at;
	u32 link_lost;
	u32 req_status;
	unsigned long rates_stamp;	/* jiffies of the last rate/census read */
	struct mutex rates_lock;
	struct delayed_work recover_work;
	/* firmware upload + boot config, off the probe path (~10 s over MDIO) */
	struct work_struct fw_work;
	bool warm_boot;
	bool bringup_done;		/* fw_work has run: the status poll may */
	bool suspended;			/* poll and recovery are disabled */
	bool init_once;			/* sysfs group and hwmon exist */
	bool brought_up;		/* fw_work has run at least once */
	bool fw_missing;		/* no firmware file: retrying is pointless */
	/*
	 * The SoC is a node on the coax only while the interface is up.
	 * started is what the interface wants, coax_work makes it so.
	 */
	struct delayed_work coax_work;
	bool started;			/* the interface is up */
	bool joined;			/* boot config sent: the SoC joins the coax */
	bool soc_off;			/* held in reset, the interface is down */
	bool cfg_stale;			/* config edited since it was sent */
	bool security_enabled;
	const char *fw_name;
	char soc_version[64];
	char fw_version[64];	/* real firmware build string, via mailbox */

	/* Mailbox command region (computed after boot from the layout word) */
	bool mbox_ready;
	struct mutex mbox_lock;	/* serializes whole mailbox transactions */
	u32 mbox_cmdid_addr;
	u32 mbox_cmdstart_addr;
	u32 mbox_rsp_res_addr;
	u32 mbox_rsp_start_addr;
	u32 mbox_cmd_byte_max;

	/*
	 * Boot config retained for live reconfiguration: private copies of the
	 * config blobs (clink is editable in place via the moca_cfg_* sysfs
	 * attrs) plus the once-derived GUID.  A write repacks and re-admits.
	 */
	struct mxl371x_cfg_blobs cfg_blobs;	/* .data = priv-owned copies */
	u8 *clink_cfg;				/* writable handle to cfg_blobs.clink */
	u32 cfg_guid_hi, cfg_guid_lo;
	bool cfg_ready;				/* blobs retained, reconfig possible */
	struct mutex cfg_lock;			/* protects clink_cfg / cfg_guid (brief) */
	struct mutex apply_lock;		/* serializes the long SoC re-init/apply */


	/* Statistics */
	struct {
		u64 tx_packets;
		u64 tx_bytes;
		u64 tx_dropped;
		u64 tx_broadcast;
		u64 tx_multicast;
		u64 rx_packets;
		u64 rx_bytes;
		u64 rx_dropped;
		u64 rx_errors;
	} stats;

	/* Attribute values read from the SoC on demand; attr_lock for all. */
	struct mutex attr_lock;
	struct mxl371x_cached drops_c, mps_state_c, mps_report_c, lq_c;
	u64 drops;
	u32 mps_state;
	u32 mps_report_type;
	u8 mps_report[MXL_MPS_REPORT_LEN];
	char *lq_text;			/* PAGE_SIZE, the last moca_link_quality */
	int lq_len;

	struct delayed_work stats_poll;
	struct device *hwmon_dev;
	const char *label;		/* the board's name for the port, or NULL */
};

static int mxl371x_read_page(struct phy_device *phydev)
{
	return __phy_read(phydev, MXL371X_PAGE_SELECT);
}

static int mxl371x_write_page(struct phy_device *phydev, int page)
{
	return __phy_write(phydev, MXL371X_PAGE_SELECT, page);
}

/*
 * Poll the command/status register (0x1b) until the access engine is idle.
 * Must be called with the MDIO bus already locked (busy bits clear when the
 * low byte reads 0; 0xff = error).
 */
static int mxl371x_wait_ready(struct phy_device *phydev)
{
	int i, val;

	for (i = 0; i < MXL371X_CMD_READY_RETRIES; i++) {
		val = __phy_read(phydev, MXL371X_MDIO_CMD);
		if (val < 0)
			return val;
		if ((val & MXL371X_CMD_STATUS_MASK) == MXL371X_CMD_STATUS_MASK)
			return -EIO;
		if ((val & MXL371X_CMD_STATUS_MASK) == 0)
			return 0;
	}
	return -ETIMEDOUT;
}

static int mxl371x_read_mem32(struct phy_device *phydev, u32 addr, u32 *val)
{
	int ret, hi, lo;

	phy_lock_mdio_bus(phydev);

	ret = mxl371x_wait_ready(phydev);
	if (ret < 0)
		goto out;

	ret = __phy_write(phydev, MXL371X_MDIO_ADDR_HI, (addr >> 16) & 0xffff);
	if (!ret)
		ret = __phy_write(phydev, MXL371X_MDIO_ADDR_LO, addr & 0xffff);
	if (!ret)
		ret = __phy_write(phydev, MXL371X_MDIO_CMD, MXL371X_CMD_READ);
	if (ret < 0)
		goto out;

	ret = mxl371x_wait_ready(phydev);
	if (ret < 0)
		goto out;

	hi = __phy_read(phydev, MXL371X_MDIO_DATA_HI);
	lo = __phy_read(phydev, MXL371X_MDIO_DATA_LO);
	if (hi < 0 || lo < 0) {
		ret = -EIO;
		goto out;
	}

	*val = ((u32)(hi & 0xffff) << 16) | (lo & 0xffff);
	ret = 0;
out:
	phy_unlock_mdio_bus(phydev);
	return ret;
}

static int mxl371x_read_mem64(struct phy_device *phydev, u32 addr, u64 *val)
{
	u32 val_lo, val_hi;
	int ret;

	ret = mxl371x_read_mem32(phydev, addr, &val_lo);
	if (ret < 0)
		return ret;

	ret = mxl371x_read_mem32(phydev, addr + 4, &val_hi);
	if (ret < 0)
		return ret;

	*val = ((u64)val_hi << 32) | val_lo;
	return 0;
}

static int mxl371x_write_mem32(struct phy_device *phydev, u32 addr, u32 val)
{
	int ret;

	phy_lock_mdio_bus(phydev);

	ret = mxl371x_wait_ready(phydev);
	if (ret < 0)
		goto out;

	ret = __phy_write(phydev, MXL371X_MDIO_ADDR_HI, (addr >> 16) & 0xffff);
	if (!ret)
		ret = __phy_write(phydev, MXL371X_MDIO_ADDR_LO, addr & 0xffff);
	if (!ret)
		ret = __phy_write(phydev, MXL371X_MDIO_DATA_HI, (val >> 16) & 0xffff);
	if (!ret)
		ret = __phy_write(phydev, MXL371X_MDIO_DATA_LO, val & 0xffff);
	if (!ret)
		ret = __phy_write(phydev, MXL371X_MDIO_CMD, MXL371X_CMD_WRITE);
out:
	phy_unlock_mdio_bus(phydev);
	return ret;
}

/*
 * Stream a block of 32-bit words to consecutive SoC addresses using the MDIO
 * "turbo" auto-increment mode: latch the base address once, then push word
 * after word.  Words must already be in SoC byte order.  Used for the bulk
 * firmware upload.
 */
static int mxl371x_turbo_write_block(struct phy_device *phydev, u32 addr,
				     const u32 *words, u32 count)
{
	int ret;
	u32 i;

	phy_lock_mdio_bus(phydev);

	ret = mxl371x_wait_ready(phydev);
	if (ret < 0)
		goto out;

	/* Turbo open: latch base address (low half is written twice). */
	ret = __phy_write(phydev, MXL371X_MDIO_ADDR_HI, (addr >> 16) & 0xffff);
	if (!ret)
		ret = __phy_write(phydev, MXL371X_MDIO_ADDR_LO, addr & 0xffff);
	if (!ret)
		ret = __phy_write(phydev, MXL371X_MDIO_ADDR_LO, addr & 0xffff);
	if (ret < 0)
		goto out;

	for (i = 0; i < count; i++) {
		ret = __phy_write(phydev, MXL371X_MDIO_DATA_HI,
				  (words[i] >> 16) & 0xffff);
		if (!ret)
			ret = __phy_write(phydev, MXL371X_MDIO_DATA_LO,
					  words[i] & 0xffff);
		if (!ret)
			ret = __phy_write(phydev, MXL371X_MDIO_CMD,
					  MXL371X_CMD_TURBO_WRITE);
		if (ret < 0)
			break;
	}

	/* Turbo close (best effort). */
	__phy_write(phydev, MXL371X_MDIO_CMD, MXL371X_CMD_CLOSE);
out:
	phy_unlock_mdio_bus(phydev);
	return ret;
}

/* Temperature sensor reading */
static int mxl371x_read_temp_raw(struct phy_device *phydev, u32 *t0, u32 *t1)
{
	int ret;

	/*
	 * Get T0 reading.  A conversion starts on the start bit's rising
	 * edge, and the previous reading left it set: clear it first, as for
	 * T1, or T0 is the last reading's T1 and the difference is garbage.
	 */
	ret = mxl371x_write_mem32(phydev, MXL371X_TSENS_CTRL_REG, 0x01130003);
	if (ret < 0)
		return ret;

	ret = mxl371x_write_mem32(phydev, MXL371X_RADIO_TSENS_REG1, 0x31000001);
	if (ret < 0)
		return ret;

	ret = mxl371x_write_mem32(phydev, MXL371X_RADIO_TSENS_REG2, 0x00000401);
	if (ret < 0)
		return ret;

	ret = mxl371x_write_mem32(phydev, MXL371X_RADIO_TSENS_REG3, 0x00000001);
	if (ret < 0)
		return ret;

	ret = mxl371x_write_mem32(phydev, MXL371X_TSENS_CTRL_REG, 0x01130103);
	if (ret < 0)
		return ret;

	usleep_range(30000, 40000);

	ret = mxl371x_read_mem32(phydev, MXL371X_TSENS_DATA_REG, t0);
	if (ret < 0)
		return ret;

	/* Get T1 reading */
	ret = mxl371x_write_mem32(phydev, MXL371X_TSENS_CTRL_REG, 0x01130003);
	if (ret < 0)
		return ret;

	ret = mxl371x_write_mem32(phydev, MXL371X_RADIO_TSENS_REG2, 0x00000411);
	if (ret < 0)
		return ret;

	ret = mxl371x_write_mem32(phydev, MXL371X_TSENS_CTRL_REG, 0x01130003);
	if (ret < 0)
		return ret;

	ret = mxl371x_write_mem32(phydev, MXL371X_TSENS_CTRL_REG, 0x01130103);
	if (ret < 0)
		return ret;

	usleep_range(30000, 40000);

	ret = mxl371x_read_mem32(phydev, MXL371X_TSENS_DATA_REG, t1);
	if (ret < 0)
		return ret;

	return 0;
}

static int mxl371x_calc_temp(u32 t0, u32 t1)
{
	s64 delta, temp;

	delta = (s64)(t1 - t0);
	temp = (delta * MXL371X_TSENS_COEFF_A) / MXL371X_TSENS_RSSI_MAX;
	temp -= MXL371X_TSENS_COEFF_B;

	return (int)temp;
}

/* Update statistics from hardware */
static void mxl371x_update_stats(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	int ret;

	ret = mxl371x_read_mem64(phydev, MOCA_STATS_TX_TOTAL_PKTS,
				 &priv->stats.tx_packets);
	ret |= mxl371x_read_mem64(phydev, MOCA_STATS_TX_TOTAL_BYTES,
				  &priv->stats.tx_bytes);
	ret |= mxl371x_read_mem64(phydev, MOCA_STATS_TX_DROPPED_PKTS,
				  &priv->stats.tx_dropped);
	ret |= mxl371x_read_mem64(phydev, MOCA_STATS_TX_BCAST_PKTS,
				  &priv->stats.tx_broadcast);
	ret |= mxl371x_read_mem64(phydev, MOCA_STATS_TX_MCAST_PKTS,
				  &priv->stats.tx_multicast);
	ret |= mxl371x_read_mem64(phydev, MOCA_STATS_RX_TOTAL_PKTS,
				  &priv->stats.rx_packets);
	ret |= mxl371x_read_mem64(phydev, MOCA_STATS_RX_TOTAL_BYTES,
				  &priv->stats.rx_bytes);
	ret |= mxl371x_read_mem64(phydev, MOCA_STATS_RX_DROPPED_PKTS,
				  &priv->stats.rx_dropped);
	ret |= mxl371x_read_mem64(phydev, MOCA_STATS_RX_ERROR_PKTS,
				  &priv->stats.rx_errors);

	if (ret < 0)
		dev_warn_ratelimited(dev, "Failed to update MoCA statistics\n");
}

static int mxl371x_mbox_cmd(struct phy_device *phydev, u16 cmd_id,
			    const u32 *payload, u32 payload_len,
			    u32 *rsp, u32 rsp_max_words, u32 poll_retries);

/* PHY rate (Mbps) for one type-2 FMR link entry. */
static u16 mxl371x_fmr_rate(u8 cp, u16 nbits)
{
	u32 denom = ((u32)cp + 138) * 52;

	if (!nbits || !denom)
		return 0;
	return min_t(u32, ((u32)nbits * 1200) / denom, U16_MAX);
}

/*
 * Read the per-link MoCA coax PHY rates (GetFmrInfo, table type 2) and cache
 * the TX (our node -> peer) and RX (peer -> our node) rate to each active
 * node.  These are per-peer, asymmetric and dynamic, so they are surfaced via
 * sysfs and ethtool -S, never as the fixed Ethernet interface speed.
 */
static void mxl371x_read_phy_rates(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	u32 my = priv->node_id, active = priv->active_nodes;
	u16 tx[MXL_MOCA_MAX_NODES] = {}, rx[MXL_MOCA_MAX_NODES] = {};
	int n, peer;

	/*
	 * Query one node's FMR row per call (payload node mask = BIT(n)): a
	 * full multi-node type-2 FMR overflows the 416-byte response, so we
	 * page per node.  Node n's row holds the rates from n to every peer --
	 * the n==us row is our TX, and entry [us] of every row is our RX.
	 */
	for (n = 0; n < MXL_MOCA_MAX_NODES; n++) {
		u32 rsp[MXL_MOCA_FMR_RSP_LEN / 4];
		u32 pl[2];
		u8 *b = (u8 *)rsp;
		int ret, nbytes, i, dp;

		if (!(active & BIT(n)))
			continue;
		pl[0] = BIT(n);
		pl[1] = MXL_MOCA_FMR_TYPE_DETAILED;
		ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_GET_FMR_INFO & 0xffff,
				       pl, sizeof(pl), rsp, ARRAY_SIZE(rsp),
				       MXL371X_MBOX_POLL_STATUS);
		if (ret < MXL_MOCA_FMR_DATA_OFF + 6 || rsp[0] != 0)
			continue;
		nbytes = min_t(int, ret, MXL_MOCA_FMR_RSP_LEN);

		/* FMR payload is big-endian within each word -- repack to an
		 * MSB-first byte stream (in place; status already checked). */
		for (i = 0; i * 4 < nbytes; i++) {
			u32 w = rsp[i];

			b[i * 4 + 0] = w >> 24;
			b[i * 4 + 1] = w >> 16;
			b[i * 4 + 2] = w >> 8;
			b[i * 4 + 3] = w;
		}

		/* Single node block starts at DATA_OFF; 6 bytes per peer. */
		dp = MXL_MOCA_FMR_DATA_OFF;
		for (peer = 0; peer < MXL_MOCA_MAX_NODES; peer++, dp += 6) {
			u16 nbits, rate;
			u8 cp;

			if (dp + 6 > nbytes)
				break;
			cp = b[dp];
			nbits = (b[dp + 2] << 8) | b[dp + 3];
			rate = mxl371x_fmr_rate(cp, nbits);
			if (n == my)
				tx[peer] = rate;
			if (peer == my)
				rx[n] = rate;
		}
	}

	/*
	 * Publish the freshly built matrix in one shot so a concurrent sysfs /
	 * ethtool reader never sees a half-updated (zeroed) table.
	 */
	memcpy(priv->phy_rate_tx, tx, sizeof(tx));
	memcpy(priv->phy_rate_rx, rx, sizeof(rx));

	/* Headline = TX rate to the NC, else the first nonzero peer rate. */
	priv->phy_rate = tx[priv->nc_node_id & 0xf];
	for (peer = 0; !priv->phy_rate && peer < MXL_MOCA_MAX_NODES; peer++)
		priv->phy_rate = tx[peer];
}

/*
 * Read the per-node census (GetNetInfo) for every active node: GUID + MoCA
 * version, so the router can enumerate the other MoCA adapters by their stable
 * GUID.  Cached into priv and surfaced via the moca_nodes sysfs attribute.
 */
static void mxl371x_read_node_info(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	u32 active = priv->active_nodes;
	int n;

	for (n = 0; n < MXL_MOCA_MAX_NODES; n++) {
		u32 rsp[MXL_MOCA_NET_INFO_RSP_LEN / 4];
		u32 pl = n, hi, lo;
		u8 g[ETH_ALEN];
		int ret;

		priv->node_guid_valid[n] = false;
		priv->node_moca_ver[n] = 0;
		if (!(active & BIT(n)))
			continue;

		ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_GET_NET_INFO & 0xffff,
				       &pl, sizeof(pl), rsp, ARRAY_SIZE(rsp),
				       MXL371X_MBOX_POLL_STATUS);
		if (ret < MXL_MOCA_NI_OFF_MOCAVER + 4)
			continue;

		priv->node_moca_ver[n] = rsp[MXL_MOCA_NI_OFF_MOCAVER / 4] & 0xff;

		hi = rsp[MXL_MOCA_NI_OFF_GUID_HI / 4];
		lo = rsp[MXL_MOCA_NI_OFF_GUID_LO / 4];
		g[0] = hi >> 24; g[1] = hi >> 16; g[2] = hi >> 8; g[3] = hi;
		g[4] = lo >> 24; g[5] = lo >> 16;

		/* Publish only a plausible unicast GUID, so an unconfirmed
		 * offset blanks the field rather than printing junk. */
		if (!is_zero_ether_addr(g) && !is_multicast_ether_addr(g)) {
			memcpy(priv->node_guid[n], g, ETH_ALEN);
			priv->node_guid_valid[n] = true;
		}
	}
}

/*
 * Update MoCA link state over the mailbox.  An earlier approach read the
 * 0x0c1000xx link-state registers directly, but on running firmware those
 * return "engine busy" -- live state is only available through mailbox
 * commands.
 *
 * GET_LOCAL_INFO carries the link-up flag (and admission status); GET_LOF gives
 * the last operating frequency once the link is up.  Returns 0 on success.
 */
static void mxl371x_refresh_rates(struct phy_device *phydev, bool force)
{
	struct mxl371x_priv *priv = phydev->priv;

	mutex_lock(&priv->rates_lock);
	if (priv->mbox_ready && priv->link_status == MOCA_LINK_UP &&
	    (force || time_after(jiffies, priv->rates_stamp + HZ))) {
		mxl371x_read_phy_rates(phydev);
		mxl371x_read_node_info(phydev);
		priv->rates_stamp = jiffies;
	}
	mutex_unlock(&priv->rates_lock);
}

static int mxl371x_read_moca_status(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	u32 rsp[MXL_MOCA_LOCAL_INFO_RSP_LEN / 4];
	u32 old_active, req;
	bool was_up;
	int ret;

	if (!priv->mbox_ready)
		return -ENODEV;

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_GET_LOCAL_INFO & 0xffff,
			       NULL, 0, rsp, ARRAY_SIZE(rsp),
			       MXL371X_MBOX_POLL_STATUS);
	if (ret < MXL_MOCA_LOCAL_INFO_RSP_LEN)
		return ret < 0 ? ret : -EIO;

	was_up = priv->link_status == MOCA_LINK_UP;
	old_active = priv->active_nodes;
	req = rsp[MXL_MOCA_LI_OFF_REQSTATUS / 4];

	priv->link_status = (rsp[MXL_MOCA_LI_OFF_LINKSTATUS / 4] == 1) ?
			    MOCA_LINK_UP : MOCA_LINK_DOWN;
	if (priv->link_status == MOCA_LINK_UP && !was_up)
		priv->link_up_at = ktime_get_boottime_seconds();
	else if (priv->link_status != MOCA_LINK_UP && was_up)
		priv->link_lost++;
	priv->adm_status   = rsp[MXL_MOCA_LI_OFF_ADM / 4];
	priv->link_resets  = rsp[MXL_MOCA_LI_OFF_RESETCNT / 4];
	priv->node_id      = rsp[MXL_MOCA_LI_OFF_NODE_ID / 4];
	priv->nc_node_id   = rsp[MXL_MOCA_LI_OFF_NC_NODE_ID / 4];
	priv->network_state = rsp[MXL_MOCA_LI_OFF_NETSTATE / 4];
	priv->moca_version = rsp[MXL_MOCA_LI_OFF_MOCAVER / 4];
	priv->active_nodes = rsp[MXL_MOCA_LI_OFF_ACTIVEMASK / 4];

	/* Pairing moved the coax password: userspace has to save it. */
	if ((req & ~priv->req_status) & MXL_MOCA_REQ_PRIVACY) {
		char *env[] = { "MOCA_EVENT=privacy", NULL };

		kobject_uevent_env(&phydev->mdio.dev.kobj, KOBJ_CHANGE, env);
	}
	priv->req_status = req;

	/* LOF and per-link PHY rates are only meaningful once the link is up. */
	if (priv->link_status == MOCA_LINK_UP) {
		u32 lof[MXL_MOCA_LOF_RSP_LEN / 4];

		if (mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_GET_LOF & 0xffff,
				     NULL, 0, lof, ARRAY_SIZE(lof),
				     MXL371X_MBOX_POLL_STATUS) >=
		    MXL_MOCA_LOF_RSP_LEN)
			priv->lof = lof[MXL_MOCA_LOF_OFF_LOF / 4];

		/*
		 * Each rate read is a query per node, so keep them off the coax
		 * unless the network changed; readers ask for fresh ones.
		 */
		if (!was_up || priv->active_nodes != old_active ||
		    time_after(jiffies, priv->rates_stamp + MXL_MOCA_RATES_MAX_AGE))
			mxl371x_refresh_rates(phydev, true);
	} else {
		priv->phy_rate = 0;
		memset(priv->phy_rate_tx, 0, sizeof(priv->phy_rate_tx));
		memset(priv->phy_rate_rx, 0, sizeof(priv->phy_rate_rx));
		memset(priv->node_guid_valid, 0, sizeof(priv->node_guid_valid));
		memset(priv->node_moca_ver, 0, sizeof(priv->node_moca_ver));
	}

	return 0;
}

/*
 * Poll SoC health (GET_SOC_STATUS): word0 == 1 is healthy, word1 is the fatal
 * code.  After a few unhealthy reads in a row the firmware has genuinely
 * faulted (e.g. a runtime cal/IQ error) and would stay dead; a mailbox that
 * stops answering altogether is the same fault.  Returns true when the SoC
 * needs a re-init, which the caller must not run from this work: mxl371x_reinit
 * waits for it.
 */
#define MXL_MOCA_SOC_FAIL_LIMIT		3
#define MXL_MOCA_RECOVER_RETRY		(60 * HZ)
/* How long an interface is down before the SoC leaves the coax. */
#define MXL_MOCA_LEAVE_DELAY		(10 * HZ)

static bool mxl371x_check_soc_health(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	u32 rsp[MXL_MOCA_SOC_STATUS_RSP_LEN / 4];
	int ret;

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_GET_SOC_STATUS & 0xffff,
			       NULL, 0, rsp, ARRAY_SIZE(rsp),
			       MXL371X_MBOX_POLL_STATUS);
	if (ret < MXL_MOCA_SOC_STATUS_RSP_LEN) {
		if (++priv->mbox_fail_count < MXL_MOCA_SOC_FAIL_LIMIT)
			return false;	/* may be a flaky read */
		dev_err(&phydev->mdio.dev,
			"MoCA mailbox not answering (%d); re-initialising\n", ret);
		priv->mbox_fail_count = 0;
		return true;
	}
	priv->mbox_fail_count = 0;

	priv->soc_healthy = (rsp[MXL_MOCA_SOC_STATUS_OFF_STATUS / 4] == 1);
	if (priv->soc_healthy) {
		priv->soc_fail_count = 0;
		return false;
	}

	if (++priv->soc_fail_count < MXL_MOCA_SOC_FAIL_LIMIT) {
		dev_warn(&phydev->mdio.dev,
			 "MoCA SoC unhealthy (status=%u fatal=0x%x) %d/%d\n",
			 rsp[MXL_MOCA_SOC_STATUS_OFF_STATUS / 4],
			 rsp[MXL_MOCA_SOC_STATUS_OFF_FATAL / 4],
			 priv->soc_fail_count, MXL_MOCA_SOC_FAIL_LIMIT);
		return false;
	}

	dev_err(&phydev->mdio.dev,
		"MoCA SoC fault persisted (fatal=0x%x); re-initialising\n",
		rsp[MXL_MOCA_SOC_STATUS_OFF_FATAL / 4]);
	priv->soc_fail_count = 0;
	return true;
}

static void mxl371x_recover_work(struct work_struct *work)
{
	struct mxl371x_priv *priv = container_of(work, struct mxl371x_priv,
						 recover_work.work);

	if (mxl371x_reinit(priv->phydev) < 0)
		schedule_delayed_work(&priv->recover_work,
				      MXL_MOCA_RECOVER_RETRY);
}

static void mxl371x_stats_poll_work(struct work_struct *work)
{
	struct mxl371x_priv *priv = container_of(work, struct mxl371x_priv,
						 stats_poll.work);
	struct phy_device *phydev = priv->phydev;
	unsigned long delay = HZ;

	/*
	 * Re-read the live MoCA link state over the mailbox.  This must run
	 * regardless of attached_dev (a DSA/phylink port may not set it): it is
	 * the only path that keeps link_status current after the initial probe
	 * read.  Stats need the netdev, so they stay gated on attached_dev.
	 */
	if (priv->mbox_ready) {
		if (mxl371x_read_moca_status(phydev) < 0)
			delay = 5 * HZ;
		else if (phydev->attached_dev)
			mxl371x_update_stats(phydev);

		/*
		 * Watchdog the SoC; the re-init restarts this poll.  Without
		 * the config blobs there is no re-init, it would only fail
		 * every minute with this poll stopped: keep polling instead.
		 */
		if (mxl371x_check_soc_health(phydev) && priv->cfg_ready) {
			schedule_delayed_work(&priv->recover_work, 0);
			return;
		}
	} else if (priv->cfg_ready && !priv->fw_missing) {
		/*
		 * The firmware is not running: it did not start at boot, or a
		 * re-init failed.  Nothing else would start it again, so retry
		 * later; the re-init restarts this poll.
		 */
		schedule_delayed_work(&priv->recover_work,
				      MXL_MOCA_RECOVER_RETRY);
		return;
	}

	/* DIAG: track the host-interface mode register; log only when it
	 * changes so we catch a runtime revert of HSGMII without spamming. */
	{
		static int last_sgmii_ctrl = -1;
		int cur = phy_read_paged(phydev, MXL371X_SGMII_CTRL, 0x10);

		if (cur != last_sgmii_ctrl) {
			dev_info(&phydev->mdio.dev,
				 "DIAG SGMII_CTRL(0xa000/0x10) now=0x%04x (was 0x%04x)\n",
				 cur, last_sgmii_ctrl);
			last_sgmii_ctrl = cur;
		}
	}

	schedule_delayed_work(&priv->stats_poll, delay);
}

/* Standard ethtool PHY statistics */
static void mxl371x_get_phy_stats(struct phy_device *phydev,
				  struct ethtool_eth_phy_stats *phy_stats,
				  struct ethtool_phy_stats *phydev_stats)
{
	struct mxl371x_priv *priv = phydev->priv;

	phydev_stats->rx_packets = priv->stats.rx_packets;
	phydev_stats->rx_bytes = priv->stats.rx_bytes;
	phydev_stats->rx_errors = priv->stats.rx_errors;
	phydev_stats->tx_packets = priv->stats.tx_packets;
	phydev_stats->tx_bytes = priv->stats.tx_bytes;
	phydev_stats->tx_errors = priv->stats.tx_dropped;
}

/* HWMON temperature sensor support */
static int mxl371x_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			      u32 attr, int channel, long *val)
{
	struct phy_device *phydev = dev_get_drvdata(dev);
	struct mxl371x_priv *priv = phydev->priv;
	u32 t0 = 0, t1 = 0;
	int ret, temp, attempt;

	if (type != hwmon_temp)
		return -EOPNOTSUPP;

	switch (attr) {
	case hwmon_temp_input:
		/*
		 * The reading is a sequence of register writes and two samples.
		 * Two readers interleaving it, or a SoC re-init under it, give a
		 * wrong difference: hold apply_lock across it, and report no data
		 * rather than wait out a re-init.
		 */
		if (!mutex_trylock(&priv->apply_lock))
			return -ENODATA;
		ret = -ENODATA;
		for (attempt = 0; priv->mbox_ready && attempt < 3; attempt++) {
			ret = mxl371x_read_temp_raw(phydev, &t0, &t1);
			if (ret < 0)
				break;
			ret = -ENODATA;
			if (t1 < t0)
				continue;
			temp = mxl371x_calc_temp(t0, t1);
			if (temp < MXL371X_TEMP_MIN || temp > MXL371X_TEMP_MAX)
				continue;
			*val = temp;
			ret = 0;
			break;
		}
		mutex_unlock(&priv->apply_lock);
		if (ret == -ENODATA)
			dev_dbg(dev, "no plausible temperature (t0 %u t1 %u)\n",
				t0, t1);
		return ret;

	default:
		return -EOPNOTSUPP;
	}

	return 0;
}

static int mxl371x_hwmon_read_string(struct device *dev,
				     enum hwmon_sensor_types type,
				     u32 attr, int channel, const char **str)
{
	struct phy_device *phydev = dev_get_drvdata(dev);
	struct mxl371x_priv *priv = phydev->priv;

	if (type != hwmon_temp || attr != hwmon_temp_label)
		return -EOPNOTSUPP;

	*str = priv->label;
	return 0;
}

static umode_t mxl371x_hwmon_is_visible(const void *data,
					enum hwmon_sensor_types type,
					u32 attr, int channel)
{
	const struct phy_device *phydev = data;
	const struct mxl371x_priv *priv = phydev->priv;

	if (type != hwmon_temp)
		return 0;

	switch (attr) {
	case hwmon_temp_label:
		return priv->label ? 0444 : 0;
	case hwmon_temp_input:
		return 0444;
	default:
		return 0;
	}
}

static const struct hwmon_ops mxl371x_hwmon_ops = {
	.is_visible = mxl371x_hwmon_is_visible,
	.read = mxl371x_hwmon_read,
	.read_string = mxl371x_hwmon_read_string,
};

static const struct hwmon_channel_info *mxl371x_hwmon_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT | HWMON_T_LABEL),
	NULL
};

static const struct hwmon_chip_info mxl371x_hwmon_chip_info = {
	.ops = &mxl371x_hwmon_ops,
	.info = mxl371x_hwmon_info,
};

static int mxl371x_hwmon_init(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	struct device *hwmon_dev;

	hwmon_dev = devm_hwmon_device_register_with_info(dev, "mxl371x",
							 phydev,
							 &mxl371x_hwmon_chip_info,
							 NULL);
	if (IS_ERR(hwmon_dev))
		return PTR_ERR(hwmon_dev);

	priv->hwmon_dev = hwmon_dev;
	return 0;
}

/*
 * Did the SoC keep its firmware across our boot?  For the log only: the status
 * word is not dependable, and a firmware we did not start has no mailbox we
 * know the layout of, so it is loaded again in any case.
 */
static int mxl371x_check_firmware_running(struct phy_device *phydev)
{
	struct device *dev = &phydev->mdio.dev;
	u32 fw_status;
	int ret;

	ret = mxl371x_read_mem32(phydev, MXL371X_FW_STATUS_REG, &fw_status);
	if (ret < 0) {
		dev_warn(dev, "Cannot read firmware status: %d\n", ret);
		return 0;
	}

	if (fw_status & MXL371X_FW_RUNNING) {
		dev_info(dev, "Firmware status reads running (warm boot)\n");
		return 1;
	}

	if (fw_status & MXL371X_FW_ERROR) {
		dev_warn(dev, "Firmware in error state, will reload\n");
		return 0;
	}

	return 0;
}

/* The board keeps its base MAC as ASCII in the bootloader environment. */
#define MXL_MOCA_BASE_MAC_LEN		17
#define MXL_MOCA_BASE_MAC_OFFSET	5

/* Read the MoCA MAC of the board from the "base-mac" nvmem cell, if it has one. */
static int mxl371x_board_mac(struct device *dev, u8 *mac)
{
	char str[MXL_MOCA_BASE_MAC_LEN + 1];
	struct nvmem_cell *cell;
	size_t len;
	void *val;
	int ret = -EINVAL;

	cell = of_nvmem_cell_get(dev->of_node, "base-mac");
	if (IS_ERR(cell))
		return PTR_ERR(cell);

	val = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(val))
		return PTR_ERR(val);

	if (len == MXL_MOCA_BASE_MAC_LEN) {
		memcpy(str, val, len);
		str[len] = '\0';
		if (mac_pton(str, mac) && is_valid_ether_addr(mac)) {
			eth_addr_add(mac, MXL_MOCA_BASE_MAC_OFFSET);
			ret = 0;
		}
	}
	kfree(val);
	return ret;
}

/*
 * Derive the MoCA GUID (as the SoC eMacAddrHi/eMacAddrLo word pair) from, in
 * order: the device tree, the board's base MAC, the attached netdev MAC, or a
 * random MaxLinear-OUI address.  These two words are patched into the
 * InitParamV2 config payload.
 */
static void mxl371x_derive_guid(struct phy_device *phydev, u32 *mac_hi,
				u32 *mac_lo)
{
	struct device *dev = &phydev->mdio.dev;
	u8 mac[ETH_ALEN];

	if (dev->of_node && of_get_mac_address(dev->of_node, mac) == 0) {
		dev_info(dev, "MoCA GUID from device tree: %pM\n", mac);
	} else if (dev->of_node && mxl371x_board_mac(dev, mac) == 0) {
		dev_info(dev, "MoCA GUID from board MAC: %pM\n", mac);
	} else if (phydev->attached_dev &&
		   !is_zero_ether_addr(phydev->attached_dev->dev_addr)) {
		ether_addr_copy(mac, phydev->attached_dev->dev_addr);
		mac[0] |= 0x02;		/* locally administered */
		mac[5] ^= 0x01;		/* distinguish from host MAC */
		dev_info(dev, "MoCA GUID from netdev: %pM\n", mac);
	} else {
		mac[0] = 0x02;
		mac[1] = 0x24;
		mac[2] = 0x3e;		/* MaxLinear OUI */
		get_random_bytes(&mac[3], 3);
		dev_info(dev, "MoCA GUID generated: %pM\n", mac);
	}

	*mac_hi = (mac[0] << 24) | (mac[1] << 16) | (mac[2] << 8) | mac[3];
	*mac_lo = (mac[4] << 24) | (mac[5] << 16);
}

/* Sysfs attributes */
static ssize_t moca_link_status_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;
	const char *status;

	switch (priv->link_status) {
	case MOCA_LINK_UP:
		status = "up";
		break;
	case MOCA_LINK_SCANNING:
		status = "scanning";
		break;
	default:
		status = "down";
		break;
	}

	return sprintf(buf, "%s\n", status);
}
static DEVICE_ATTR_RO(moca_link_status);

static ssize_t moca_version_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	return sprintf(buf, "%u.%u\n", priv->moca_version >> 4,
		       priv->moca_version & 0xf);
}
static DEVICE_ATTR_RO(moca_version);

static ssize_t moca_phy_rate_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	mxl371x_refresh_rates(to_phy_device(dev), false);
	return sprintf(buf, "%u\n", priv->phy_rate);
}
static DEVICE_ATTR_RO(moca_phy_rate);

/* Per-peer coax PHY-rate matrix (Mbps); TX = us->peer, RX = peer->us. */
static ssize_t moca_phy_rates_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;
	int n, len = 0;

	mxl371x_refresh_rates(phydev, false);
	for (n = 0; n < MXL_MOCA_MAX_NODES; n++) {
		if (n == priv->node_id || !(priv->active_nodes & BIT(n)))
			continue;
		len += sprintf(buf + len, "node%d tx=%u rx=%u Mbps\n",
			       n, priv->phy_rate_tx[n], priv->phy_rate_rx[n]);
	}
	return len;
}
static DEVICE_ATTR_RO(moca_phy_rates);

/*
 * Per-node census of the whole MoCA network: one line per active node with its
 * role, MoCA version, coax PHY rates and GUID.  This is the router-side,
 * vendor-agnostic discovery surface -- it lists every other adapter on the coax
 * by its stable GUID, with no IP needed (userspace maps GUID->IP via the bridge
 * FDB / DHCP leases to then reach each adapter's HTTP API).
 *   node<N> role=<self|nc|peer> moca=<x.y> tx=<mbps> rx=<mbps> guid=<MAC|unknown>
 */
static ssize_t moca_nodes_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	int n, len = 0;

	mxl371x_refresh_rates(to_phy_device(dev), false);
	for (n = 0; n < MXL_MOCA_MAX_NODES; n++) {
		const char *role;
		u8 ver;

		if (!(priv->active_nodes & BIT(n)))
			continue;

		role = (n == priv->node_id) ? "self" :
		       (n == priv->nc_node_id) ? "nc" : "peer";

		/* Self falls back to the locally-known version if GetNetInfo
		 * did not report one. */
		ver = priv->node_moca_ver[n];
		if (!ver && n == priv->node_id)
			ver = priv->moca_version;

		len += sprintf(buf + len,
			       "node%d role=%s moca=%u.%u tx=%u rx=%u guid=",
			       n, role, (ver >> 4) & 0xf, ver & 0xf,
			       priv->phy_rate_tx[n], priv->phy_rate_rx[n]);

		if (priv->node_guid_valid[n]) {
			len += sprintf(buf + len, "%pM\n", priv->node_guid[n]);
		} else if (n == priv->node_id && priv->cfg_ready) {
			/* Our own GUID is known from the boot config; print it so
			 * the self row is always populated (and so it can be
			 * diffed against the GetNetInfo value to confirm the
			 * GUID offset on silicon). */
			u8 m[ETH_ALEN] = {
				priv->cfg_guid_hi >> 24, priv->cfg_guid_hi >> 16,
				priv->cfg_guid_hi >> 8,  priv->cfg_guid_hi,
				priv->cfg_guid_lo >> 24, priv->cfg_guid_lo >> 16,
			};
			len += sprintf(buf + len, "%pM\n", m);
		} else {
			len += sprintf(buf + len, "unknown\n");
		}
	}
	return len;
}
static DEVICE_ATTR_RO(moca_nodes);

/*
 * Reset remote MoCA node(s) over L2ME,
 * and the vendor-agnostic way to manage other adapters on the coax that expose
 * no IP.  Write "<nodemask> [seconds]" (nodemask hex or decimal, one bit per
 * node id; optional delay).  Our own node bit is always cleared so we never
 * reset ourselves.
 */
static ssize_t moca_node_reset_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;
	u32 pl[MXL_MOCA_RESET_REQ_LEN / 4];
	u32 rsp[MXL_MOCA_RESET_RSP_LEN / 4];
	unsigned int nodemask, secs = 0;
	int ret;

	if (sscanf(buf, "%i %u", &nodemask, &secs) < 1)
		return -EINVAL;

	nodemask &= ~BIT(priv->node_id);	/* never reset ourselves */
	nodemask &= 0xffff;			/* 16 nodes max */
	if (!nodemask)
		return -EINVAL;
	if (!priv->mbox_ready)
		return -ENODEV;

	pl[0] = priv->lof;	/* LOF (MHz) */
	pl[1] = nodemask;	/* nodes to reset */
	pl[2] = secs;		/* delay seconds */

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_ISSUE_RESET & 0xffff,
			       pl, sizeof(pl), rsp, ARRAY_SIZE(rsp),
			       MXL371X_MBOX_POLL_BOOT);
	if (ret < 4)
		return ret < 0 ? ret : -EIO;

	if (rsp[0] != MXL_MOCA_RESET_OK1 && rsp[0] != MXL_MOCA_RESET_OK2) {
		dev_warn(dev, "MoCA reset nodemask=0x%x rejected (code %u)\n",
			 nodemask, rsp[0]);
		return -EIO;
	}

	dev_info(dev, "Issued MoCA reset nodemask=0x%x lof=%u secs=%u (code %u)\n",
		 nodemask, priv->lof, secs, rsp[0]);
	return count;
}
static DEVICE_ATTR_WO(moca_node_reset);

/*
 * Generic L2ME/MoCA command passthrough.  Write "<cmdid> [w0 w1 ...]" (all hex
 * 32-bit words; first word is the command id, the rest are the request payload)
 * to issue a SoC command; read back "<resp_bytes> <w0> <w1> ..." with the
 * response words.  Requests are limited to MXL_MOCA_CMD_REQ_WORDS, which leaves
 * out the few commands with longer payloads.  Root only, to read as well: the
 * last response stays here and can hold what moca_mps_privacy keeps to root.
 */
static ssize_t moca_cmd_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;
	u32 words[MXL_MOCA_CMD_REQ_WORDS];
	int nwords = 0, ret;
	const char *p = buf;

	/* parse whitespace-separated hex words: words[0]=cmdid, [1..]=payload */
	while (*p && nwords < MXL_MOCA_CMD_REQ_WORDS) {
		char *end;
		unsigned long v;

		while (*p == ' ' || *p == '\t' || *p == '\n')
			p++;
		if (!*p)
			break;
		v = simple_strtoul(p, &end, 16);
		if (end == p)
			return -EINVAL;
		words[nwords++] = (u32)v;
		p = end;
	}
	if (nwords < 1)
		return -EINVAL;
	if (!priv->mbox_ready)
		return -ENODEV;

	/* Read straight into the (large) priv response buffer under the lock so
	 * full-size responses (e.g. the 1616-byte data stats) are captured. */
	mutex_lock(&priv->cmd_lock);
	ret = mxl371x_mbox_cmd(phydev, words[0] & 0xffff,
			       nwords > 1 ? &words[1] : NULL, (nwords - 1) * 4,
			       priv->cmd_rsp, MXL_MOCA_CMD_RSP_WORDS,
			       MXL371X_MBOX_POLL_BOOT);
	priv->cmd_rsp_bytes = (ret > 0) ? min_t(int, ret, (int)sizeof(priv->cmd_rsp)) : 0;
	mutex_unlock(&priv->cmd_lock);
	if (ret < 0)
		return ret;

	dev_dbg(dev, "moca_cmd 0x%x -> %d bytes\n", words[0], ret);
	return count;
}

static ssize_t moca_cmd_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	int i, n, len = 0;

	mutex_lock(&priv->cmd_lock);
	n = priv->cmd_rsp_bytes / 4;
	len += sprintf(buf + len, "%d", priv->cmd_rsp_bytes);
	/* Compact "%08x" (no 0x) so a full-size response fits one sysfs page. */
	for (i = 0; i < n && len < PAGE_SIZE - 16; i++)
		len += sprintf(buf + len, " %08x", priv->cmd_rsp[i]);
	mutex_unlock(&priv->cmd_lock);

	len += sprintf(buf + len, "\n");
	return len;
}
static DEVICE_ATTR_ADMIN_RW(moca_cmd);

static ssize_t moca_node_id_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	return sprintf(buf, "%u\n", priv->node_id);
}
static DEVICE_ATTR_RO(moca_node_id);

static ssize_t moca_nc_node_id_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	return sprintf(buf, "%u\n", priv->nc_node_id);
}
static DEVICE_ATTR_RO(moca_nc_node_id);

static ssize_t moca_lof_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	return sprintf(buf, "%u\n", priv->lof);
}
static DEVICE_ATTR_RO(moca_lof);

static ssize_t moca_network_state_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	const char *state;

	/*
	 * The raw firmware netState enum is not fully mapped (it reads a
	 * non-obvious value in steady state), but link status is authoritative:
	 * a node with the coax link up is operating in the network.  Fall back
	 * to the firmware state only to distinguish searching from idle.
	 */
	if (priv->link_status == MOCA_LINK_UP)
		state = "network";
	else if (priv->network_state == MOCA_NET_STATE_SEARCHING)
		state = "searching";
	else
		state = "idle";

	return sprintf(buf, "%s\n", state);
}
static DEVICE_ATTR_RO(moca_network_state);

static ssize_t moca_active_nodes_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	return sprintf(buf, "0x%08x\n", priv->active_nodes);
}
static DEVICE_ATTR_RO(moca_active_nodes);

static ssize_t moca_security_enabled_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	return sprintf(buf, "%u\n", priv->security_enabled ? 1 : 0);
}
static DEVICE_ATTR_RO(moca_security_enabled);

/* SoC health as tracked by the watchdog: "ok" or "fault (N fails)". */
static ssize_t moca_soc_health_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	if (!READ_ONCE(priv->started) && !READ_ONCE(priv->joined))
		return sprintf(buf, "off\n");
	if (priv->soc_healthy)
		return sprintf(buf, "ok\n");
	return sprintf(buf, "fault (%d fails)\n", priv->soc_fail_count);
}
static DEVICE_ATTR_RO(moca_soc_health);

static ssize_t moca_chip_type_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	return sprintf(buf, "%s\n",
		       priv->soc_chip_type == MXL_MOCA_SOC_TYPE_LEUCADIA ?
		       "leucadia" : "cardiff");
}
static DEVICE_ATTR_RO(moca_chip_type);

static ssize_t moca_fw_version_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;

	/* Prefer the real build string read over the mailbox; fall back to the
	 * device/revision string derived from the SRE registers. */
	if (priv->fw_version[0])
		return sprintf(buf, "%s\n", priv->fw_version);
	return sprintf(buf, "%s\n", priv->soc_version);
}
static DEVICE_ATTR_RO(moca_fw_version);

/* MoCA GUID - read/write */
/*
 * The MoCA GUID is the eMacAddrHi/Lo word pair derived at config time and
 * injected into InitParamV2 (not a separately writable SoC register).  Show
 * the configured value; a write stages a new GUID for the next SoC init.
 */
static ssize_t moca_guid_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	u8 mac[ETH_ALEN];

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	mac[0] = priv->cfg_guid_hi >> 24;
	mac[1] = priv->cfg_guid_hi >> 16;
	mac[2] = priv->cfg_guid_hi >> 8;
	mac[3] = priv->cfg_guid_hi;
	mac[4] = priv->cfg_guid_lo >> 24;
	mac[5] = priv->cfg_guid_lo >> 16;
	mutex_unlock(&priv->cfg_lock);

	return sprintf(buf, "%pM\n", mac);
}

static ssize_t moca_guid_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	u8 mac[ETH_ALEN];

	if (!mac_pton(buf, mac))
		return -EINVAL;
	if (is_zero_ether_addr(mac))
		return -EADDRNOTAVAIL;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	priv->cfg_guid_hi = (mac[0] << 24) | (mac[1] << 16) |
			    (mac[2] << 8) | mac[3];
	priv->cfg_guid_lo = (mac[4] << 24) | (mac[5] << 16);
	mutex_unlock(&priv->cfg_lock);

	dev_info(dev, "MoCA GUID staged as %pM (applies on next SoC init)\n", mac);
	return count;
}
static DEVICE_ATTR_RW(moca_guid);

/*
 * Editable boot config (moca_cfg_*).  A write patches the in-RAM clink copy at
 * the parameter's offset; reads decode the current (possibly edited) copy.
 *
 * Changes are STAGED, not applied live: a running MoCA SoC rejects the
 * boot-config commands (UNKNOWN_CMD), so a setting only takes effect the next
 * time the SoC is (re-)initialised and the config is repacked from this copy.
 * These bytes are volatile (reset to the blob defaults on the next cold boot);
 * persistence and apply orchestration are a userspace concern (e.g. UCI writing
 * them at boot before the SoC init).
 */

/* patch one byte (under mask) of the staged clink copy */
static int moca_cfg_set_u8(struct phy_device *phydev, u32 off, u8 mask, u8 val)
{
	struct mxl371x_priv *priv = phydev->priv;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	priv->clink_cfg[off] = (priv->clink_cfg[off] & ~mask) | (val & mask);
	mutex_unlock(&priv->cfg_lock);
	return 0;
}

/* read one byte of the clink copy, or -ENODEV if no config is loaded */
static int moca_cfg_get_u8(struct phy_device *phydev, u32 off)
{
	struct mxl371x_priv *priv = phydev->priv;
	int v;

	mutex_lock(&priv->cfg_lock);
	v = priv->cfg_ready ? priv->clink_cfg[off] : -ENODEV;
	mutex_unlock(&priv->cfg_lock);
	return v;
}

/* plain full-byte RW parameter */
#define MOCA_CFG_U8_ATTR(_name, _off)					      \
static ssize_t moca_cfg_##_name##_show(struct device *dev,		      \
		struct device_attribute *attr, char *buf)		      \
{									      \
	int v = moca_cfg_get_u8(to_phy_device(dev), (_off));		      \
									      \
	return v < 0 ? v : sprintf(buf, "%u\n", v);			      \
}									      \
static ssize_t moca_cfg_##_name##_store(struct device *dev,		      \
		struct device_attribute *attr, const char *buf, size_t count) \
{									      \
	u8 val;								      \
	int ret;							      \
									      \
	if (kstrtou8(buf, 0, &val))					      \
		return -EINVAL;						      \
	ret = moca_cfg_set_u8(to_phy_device(dev), (_off), 0xff, val);	      \
	return ret ? ret : count;					      \
}									      \
static DEVICE_ATTR_RW(moca_cfg_##_name)

MOCA_CFG_U8_ATTR(beacon_tx_power, MXL_CLINK_OFF_BEACONPWR);
MOCA_CFG_U8_ATTR(max_tx_power, MXL_CLINK_OFF_MAXPWR);
MOCA_CFG_U8_ATTR(freq_band_mask, MXL_CLINK_OFF_FREQBAND);

/* preferred NC: clink[0x24] bit5 (0/1) */
static ssize_t moca_cfg_preferred_nc_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	int v = moca_cfg_get_u8(to_phy_device(dev), MXL_CLINK_OFF_NCSEARCH);

	return v < 0 ? v : sprintf(buf, "%u\n", !!(v & MXL_CLINK_NC_BIT));
}
static ssize_t moca_cfg_preferred_nc_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	u8 val;
	int ret;

	if (kstrtou8(buf, 0, &val) || val > 1)
		return -EINVAL;
	ret = moca_cfg_set_u8(to_phy_device(dev), MXL_CLINK_OFF_NCSEARCH,
			      MXL_CLINK_NC_BIT, val ? MXL_CLINK_NC_BIT : 0);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(moca_cfg_preferred_nc);

/* network search: clink[0x24] bits3-4 (0=off,1,2) */
static ssize_t moca_cfg_network_search_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	int v = moca_cfg_get_u8(to_phy_device(dev), MXL_CLINK_OFF_NCSEARCH);

	return v < 0 ? v : sprintf(buf, "%u\n",
		(unsigned int)(v & MXL_CLINK_NETSEARCH_MASK) >>
		MXL_CLINK_NETSEARCH_SHIFT);
}
static ssize_t moca_cfg_network_search_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	u8 val;
	int ret;

	if (kstrtou8(buf, 0, &val) || val > 2)
		return -EINVAL;
	ret = moca_cfg_set_u8(to_phy_device(dev), MXL_CLINK_OFF_NCSEARCH,
			      MXL_CLINK_NETSEARCH_MASK,
			      val << MXL_CLINK_NETSEARCH_SHIFT);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(moca_cfg_network_search);

/* security mode: clink[0x27] (0=off, 1=on -> 0x00/0xff) */
static ssize_t moca_cfg_security_mode_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	int v = moca_cfg_get_u8(to_phy_device(dev), MXL_CLINK_OFF_SECMODE);

	return v < 0 ? v : sprintf(buf, "%u\n", !!v);
}
static ssize_t moca_cfg_security_mode_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	u8 val;
	int ret;

	if (kstrtou8(buf, 0, &val) || val > 1)
		return -EINVAL;
	ret = moca_cfg_set_u8(to_phy_device(dev), MXL_CLINK_OFF_SECMODE,
			      0xff, val ? 0xff : 0x00);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(moca_cfg_security_mode);

/* last operating frequency: clink[0xc8] u16 LE (MHz) */
static ssize_t moca_cfg_lof_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	int lo, hi;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	lo = priv->clink_cfg[MXL_CLINK_OFF_LOF];
	hi = priv->clink_cfg[MXL_CLINK_OFF_LOF + 1];
	mutex_unlock(&priv->cfg_lock);
	return sprintf(buf, "%u\n", lo | (hi << 8));
}
static ssize_t moca_cfg_lof_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	u16 val;

	if (kstrtou16(buf, 0, &val))
		return -EINVAL;
	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	priv->clink_cfg[MXL_CLINK_OFF_LOF] = val & 0xff;
	priv->clink_cfg[MXL_CLINK_OFF_LOF + 1] = val >> 8;
	mutex_unlock(&priv->cfg_lock);
	return count;
}
static DEVICE_ATTR_RW(moca_cfg_lof);

/*
 * MoCA privacy password (write-only: a secret must not be read back).  Accepts
 * up to 17 decimal digits and stages it into every per-band slot (the
 * "mocapassword" setting).  Takes effect on the next SoC init (staged).
 */
static ssize_t moca_cfg_password_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	size_t len = count;
	int i;

	if (len && buf[len - 1] == '\n')	/* tolerate a trailing newline */
		len--;
	if (len == 0 || len > MXL_CLINK_PWD_MAXLEN)
		return -EINVAL;
	for (i = 0; i < len; i++)
		if (buf[i] < '0' || buf[i] > '9')
			return -EINVAL;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	for (i = 0; i < MXL_CLINK_PWD_BANDS; i++) {
		u8 *slot = priv->clink_cfg + MXL_CLINK_OFF_PASSWORD +
			   i * MXL_CLINK_PWD_STRIDE;

		memset(slot, 0, MXL_CLINK_PWD_STRIDE);
		memcpy(slot, buf, len);
	}
	mutex_unlock(&priv->cfg_lock);
	return count;
}
static DEVICE_ATTR_WO(moca_cfg_password);

/*
 * MoCA enhanced-privacy password (write-only).  Up to 64 decimal digits staged
 * into the single clink field at 0x285, zero-padded (the "enhancedpassword"
 * setting).  Takes effect on the next SoC init (staged).
 */
static ssize_t moca_cfg_enhanced_password_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	size_t len = count;
	int i;

	if (len && buf[len - 1] == '\n')
		len--;
	if (len == 0 || len > MXL_CLINK_ENHPWD_LEN)
		return -EINVAL;
	for (i = 0; i < len; i++)
		if (buf[i] < '0' || buf[i] > '9')
			return -EINVAL;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	memset(priv->clink_cfg + MXL_CLINK_OFF_ENHPWD, 0, MXL_CLINK_ENHPWD_LEN);
	memcpy(priv->clink_cfg + MXL_CLINK_OFF_ENHPWD, buf, len);
	mutex_unlock(&priv->cfg_lock);
	return count;
}
static DEVICE_ATTR_WO(moca_cfg_enhanced_password);

/* Enhanced-privacy mode: clink[0x284] (0-7). */
static ssize_t moca_cfg_enhanced_privacy_mode_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	int v = moca_cfg_get_u8(to_phy_device(dev), MXL_CLINK_OFF_ENHPRIVMODE);

	return v < 0 ? v : sprintf(buf, "%u\n", v);
}
static ssize_t moca_cfg_enhanced_privacy_mode_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	u8 val;
	int ret;

	if (kstrtou8(buf, 0, &val) || val > MXL_CLINK_ENHPRIVMODE_MAX)
		return -EINVAL;
	ret = moca_cfg_set_u8(to_phy_device(dev), MXL_CLINK_OFF_ENHPRIVMODE,
			      0xff, val);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(moca_cfg_enhanced_privacy_mode);

/* Network name: up to 0x20 printable ASCII bytes at clink[0x2d4]. */
static ssize_t moca_cfg_network_name_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	char name[MXL_CLINK_NETNAME_LEN + 1];

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	memcpy(name, priv->clink_cfg + MXL_CLINK_OFF_NETNAME,
	       MXL_CLINK_NETNAME_LEN);
	mutex_unlock(&priv->cfg_lock);
	name[MXL_CLINK_NETNAME_LEN] = '\0';
	return sprintf(buf, "%s\n", name);
}
static ssize_t moca_cfg_network_name_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	size_t len = count;
	int i;

	if (len && buf[len - 1] == '\n')	/* tolerate a trailing newline */
		len--;
	if (len > MXL_CLINK_NETNAME_LEN)
		return -EINVAL;
	for (i = 0; i < len; i++)
		if (buf[i] < 0x20 || buf[i] > 0x7e)	/* printable ASCII only */
			return -EINVAL;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	memset(priv->clink_cfg + MXL_CLINK_OFF_NETNAME, 0, MXL_CLINK_NETNAME_LEN);
	memcpy(priv->clink_cfg + MXL_CLINK_OFF_NETNAME, buf, len);
	mutex_unlock(&priv->cfg_lock);
	return count;
}
static DEVICE_ATTR_RW(moca_cfg_network_name);

/*
 * Coax tuning fields of clink.bin.  Band-indexed ones hold one value per band
 * (D, D-low, D-high, E, F-sat, F-cable, H, custom); a write sets every band
 * and a read reports band D.
 */
enum moca_cfg_kind {
	MOCA_CFG_NUM,		/* one little-endian value */
	MOCA_CFG_BAND_BYTES,	/* one byte per band */
	MOCA_CFG_BAND_BITS,	/* @width bits per band, little-endian */
};

struct moca_cfg_field {
	struct device_attribute attr;
	u16 off;
	u8 bytes;		/* NUM/BAND_BITS: size of the whole field */
	u8 width;		/* BAND_BITS: bits per band */
	u32 max;
	enum moca_cfg_kind kind;
};

#define MXL_CLINK_BANDS		8

static u32 moca_cfg_get_le(const u8 *p, u8 bytes)
{
	u32 v = 0;

	while (bytes--)
		v = (v << 8) | p[bytes];
	return v;
}

static void moca_cfg_put_le(u8 *p, u8 bytes, u32 v)
{
	while (bytes--) {
		*p++ = v;
		v >>= 8;
	}
}

static ssize_t moca_cfg_field_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	const struct moca_cfg_field *f =
		container_of(attr, struct moca_cfg_field, attr);
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	u32 v;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	switch (f->kind) {
	case MOCA_CFG_NUM:
		v = moca_cfg_get_le(priv->clink_cfg + f->off, f->bytes);
		break;
	case MOCA_CFG_BAND_BYTES:
		v = priv->clink_cfg[f->off];
		break;
	default:
		v = moca_cfg_get_le(priv->clink_cfg + f->off, f->bytes) &
		    GENMASK(f->width - 1, 0);
		break;
	}
	mutex_unlock(&priv->cfg_lock);
	return sysfs_emit(buf, "%u\n", v);
}

static ssize_t moca_cfg_field_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	const struct moca_cfg_field *f =
		container_of(attr, struct moca_cfg_field, attr);
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	u32 val, all = 0;
	int i;

	if (kstrtou32(buf, 0, &val) || val > f->max)
		return -EINVAL;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	switch (f->kind) {
	case MOCA_CFG_NUM:
		moca_cfg_put_le(priv->clink_cfg + f->off, f->bytes, val);
		break;
	case MOCA_CFG_BAND_BYTES:
		memset(priv->clink_cfg + f->off, val, MXL_CLINK_BANDS);
		break;
	default:
		for (i = 0; i < MXL_CLINK_BANDS; i++)
			all |= val << (i * f->width);
		moca_cfg_put_le(priv->clink_cfg + f->off, f->bytes, all);
		break;
	}
	mutex_unlock(&priv->cfg_lock);
	return count;
}

#define MOCA_CFG_FIELD(_name, _kind, _off, _bytes, _width, _max)	      \
static struct moca_cfg_field moca_cfg_f_##_name = {			      \
	.attr	= __ATTR(moca_cfg_##_name, 0644, moca_cfg_field_show,	      \
			 moca_cfg_field_store),				      \
	.off	= (_off),						      \
	.bytes	= (_bytes),						      \
	.width	= (_width),						      \
	.max	= (_max),						      \
	.kind	= (_kind),						      \
}
#define MOCA_CFG_NUM_FIELD(_name, _off, _bytes, _max)			      \
	MOCA_CFG_FIELD(_name, MOCA_CFG_NUM, _off, _bytes, 0, _max)
#define MOCA_CFG_BYTES_FIELD(_name, _off, _max)				      \
	MOCA_CFG_FIELD(_name, MOCA_CFG_BAND_BYTES, _off, 0, 0, _max)
#define MOCA_CFG_BITS_FIELD(_name, _off, _bytes, _width)		      \
	MOCA_CFG_FIELD(_name, MOCA_CFG_BAND_BITS, _off, _bytes, _width,	      \
		       BIT(_width) - 1)

MOCA_CFG_BYTES_FIELD(phy_margin, 0x23c, 255);
MOCA_CFG_BYTES_FIELD(phy_margin_nper, 0x244, 255);
MOCA_CFG_BYTES_FIELD(phy_margin_vlper, 0x24c, 255);
MOCA_CFG_BYTES_FIELD(tlp_min, 0x21c, 255);
MOCA_CFG_BYTES_FIELD(tlp_max, 0x224, 255);
MOCA_CFG_BYTES_FIELD(num_channels, 0x270, 5);
MOCA_CFG_BITS_FIELD(turbo_mode, 0x002, 1, 1);
MOCA_CFG_BITS_FIELD(policing_mode, 0x016, 1, 1);
MOCA_CFG_BITS_FIELD(retx_priority, 0x01c, 4, 4);
MOCA_CFG_BITS_FIELD(tx_priority_per, 0x020, 4, 4);
MOCA_CFG_BITS_FIELD(tpc_mode, 0x254, 2, 2);
MOCA_CFG_NUM_FIELD(tpc_rate_50, 0x256, 2, 0xffff);
MOCA_CFG_NUM_FIELD(mps_privacy_down, 0x2c6, 2, 1);
MOCA_CFG_NUM_FIELD(mps_privacy_receive, 0x2c8, 2, 1);
MOCA_CFG_NUM_FIELD(mps_unpaired_time, 0x2cc, 4, 0xffffffff);
MOCA_CFG_NUM_FIELD(mps_walk_time, 0x2d0, 4, 0xffffffff);
MOCA_CFG_NUM_FIELD(tpc_rate_nper, 0x258, 2, 0xffff);
MOCA_CFG_NUM_FIELD(tpc_rate_vlper, 0x25a, 2, 0xffff);
MOCA_CFG_NUM_FIELD(lmo_mode, 0x026, 1, 0xff);
MOCA_CFG_NUM_FIELD(mii_pause_pri, 0x014, 2, 0xffff);
MOCA_CFG_NUM_FIELD(strip_vlan_tag, 0x25c, 4, 0xffff);

/*
 * RLAPM adds PHY margin by receive level, SAPM by subcarrier.  Byte 0 of each
 * blob is the mask of bands they run on (bit 0 = band D, order as above); the
 * profiles after it are picked by frequency.
 */
#define MXL_RLAPM_SLOTS		6
#define MXL_RLAPM_STRIDE	0x58
#define MXL_RLAPM_LEVELS	0x54
#define MXL_SAPM_SLOTS		4
#define MXL_SAPM_STRIDE		0x10c
#define MXL_SAPM_CARRIERS	0x100

static ssize_t moca_cfg_mask_show(struct device *dev, const u8 *mask, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	return priv->cfg_ready ? sysfs_emit(buf, "%u\n", *mask) : -ENODEV;
}

static ssize_t moca_cfg_mask_store(struct device *dev, u8 *mask,
				   const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	u8 val;

	if (kstrtou8(buf, 0, &val))
		return -EINVAL;
	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	*mask = val;
	mutex_unlock(&priv->cfg_lock);
	return count;
}

static ssize_t moca_cfg_rlapm_band_mask_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	return moca_cfg_mask_show(dev, priv->cfg_blobs.rlapm.data, buf);
}

static ssize_t moca_cfg_rlapm_band_mask_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	return moca_cfg_mask_store(dev, (u8 *)priv->cfg_blobs.rlapm.data, buf,
				   count);
}
static DEVICE_ATTR_RW(moca_cfg_rlapm_band_mask);

static ssize_t moca_cfg_sapm_band_mask_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	return moca_cfg_mask_show(dev, priv->cfg_blobs.sapm.data, buf);
}

static ssize_t moca_cfg_sapm_band_mask_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	return moca_cfg_mask_store(dev, (u8 *)priv->cfg_blobs.sapm.data, buf,
				   count);
}
static DEVICE_ATTR_RW(moca_cfg_sapm_band_mask);

/* parse "<index>:<margin> ..." into a zeroed table; returns 0 or -EINVAL */
static int moca_cfg_parse_table(const char *p, u8 *tbl, unsigned int size)
{
	unsigned int idx, margin;
	int n;

	memset(tbl, 0, size);
	while (sscanf(p, " %u:%u%n", &idx, &margin, &n) == 2) {
		if (idx >= size || margin > 255)
			return -EINVAL;
		tbl[idx] = margin;
		p += n;
	}
	return strim((char *)p)[0] ? -EINVAL : 0;
}

static int moca_cfg_show_table(char *buf, int len, const u8 *tbl,
			       unsigned int size)
{
	unsigned int i;

	for (i = 0; i < size; i++)
		if (tbl[i])
			len += sysfs_emit_at(buf, len, " %u:%u", i, tbl[i]);
	return len + sysfs_emit_at(buf, len, "\n");
}

/* "<slot> <freq MHz> <rx level>:<margin> ..." (freq 0 clears the slot) */
static ssize_t moca_cfg_rlapm_profile_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	u8 tbl[MXL_RLAPM_LEVELS], *e;
	unsigned int slot, freq;
	char *s;
	int n, ret;

	if (sscanf(buf, "%u %u%n", &slot, &freq, &n) != 2 ||
	    slot >= MXL_RLAPM_SLOTS || freq > 0xffff)
		return -EINVAL;
	s = kstrdup(buf + n, GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	ret = moca_cfg_parse_table(s, tbl, sizeof(tbl));
	kfree(s);
	if (ret)
		return ret;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	e = (u8 *)priv->cfg_blobs.rlapm.data + 4 + slot * MXL_RLAPM_STRIDE;
	moca_cfg_put_le(e, 2, freq);
	memcpy(e + 4, tbl, sizeof(tbl));
	mutex_unlock(&priv->cfg_lock);
	return count;
}

static ssize_t moca_cfg_rlapm_profile_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	const u8 *e;
	int i, len = 0;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	for (i = 0; i < MXL_RLAPM_SLOTS; i++) {
		e = priv->cfg_blobs.rlapm.data + 4 + i * MXL_RLAPM_STRIDE;
		if (!e[0] && !e[1])
			continue;
		len += sysfs_emit_at(buf, len, "%d %u", i,
				     moca_cfg_get_le(e, 2));
		len = moca_cfg_show_table(buf, len, e + 4, MXL_RLAPM_LEVELS);
	}
	mutex_unlock(&priv->cfg_lock);
	return len;
}
static DEVICE_ATTR_RW(moca_cfg_rlapm_profile);

/* "<slot> <freq MHz> <threshold> <scstart> <offset>:<margin> ..." */
static ssize_t moca_cfg_sapm_profile_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	unsigned int slot, freq, thresh;
	int scstart, n, ret;
	u8 *tbl, *e;
	char *s;

	if (sscanf(buf, "%u %u %u %d%n", &slot, &freq, &thresh, &scstart,
		   &n) != 4 || slot >= MXL_SAPM_SLOTS || freq > 0xffff ||
	    thresh > 255 || scstart < -255 || scstart > 255)
		return -EINVAL;
	tbl = kmalloc(MXL_SAPM_CARRIERS, GFP_KERNEL);
	s = kstrdup(buf + n, GFP_KERNEL);
	ret = tbl && s ? moca_cfg_parse_table(s, tbl, MXL_SAPM_CARRIERS) :
			 -ENOMEM;
	kfree(s);
	if (ret)
		goto out;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		ret = -ENODEV;
		goto out;
	}
	e = (u8 *)priv->cfg_blobs.sapm.data + 4 + slot * MXL_SAPM_STRIDE;
	moca_cfg_put_le(e, 2, freq);
	e[4] = thresh;
	moca_cfg_put_le(e + 8, 2, (u16)scstart);
	memcpy(e + 0xc, tbl, MXL_SAPM_CARRIERS);
	mutex_unlock(&priv->cfg_lock);
out:
	kfree(tbl);
	return ret ? ret : count;
}

static ssize_t moca_cfg_sapm_profile_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	const u8 *e;
	int i, len = 0;

	mutex_lock(&priv->cfg_lock);
	if (!priv->cfg_ready) {
		mutex_unlock(&priv->cfg_lock);
		return -ENODEV;
	}
	for (i = 0; i < MXL_SAPM_SLOTS; i++) {
		e = priv->cfg_blobs.sapm.data + 4 + i * MXL_SAPM_STRIDE;
		if (!e[0] && !e[1])
			continue;
		len += sysfs_emit_at(buf, len, "%d %u %u %d", i,
				     moca_cfg_get_le(e, 2), e[4],
				     (s16)moca_cfg_get_le(e + 8, 2));
		len = moca_cfg_show_table(buf, len, e + 0xc,
					  MXL_SAPM_CARRIERS);
	}
	mutex_unlock(&priv->cfg_lock);
	return len;
}
static DEVICE_ATTR_RW(moca_cfg_sapm_profile);

/*
 * Frames the SoC lost on coax receive: PDUs that failed their CRC.  GetEphyStats
 * word 10 moves with the "Rx PDU CRC failures" counter of GetEcbStats and with
 * the RX data bad count of GetNetInfo.  A link with too little SNR (power
 * control backing the sender off on a short coax, for one) shows up here.  The
 * attribute keeps its old name for the tools that already read it.
 */
static bool mxl371x_cached_fresh(const struct mxl371x_cached *c,
				 unsigned long max_age)
{
	return c->stamp && time_before(jiffies, c->stamp + max_age);
}

static void mxl371x_cached_set(struct mxl371x_cached *c, int err)
{
	c->err = err;
	c->stamp = jiffies | 1;
}

#define MXL_MOCA_CMD_GET_EPHY_STATS	0x1010013
#define MXL_EPHY_STATS_WORDS		14
#define MXL_EPHY_STATS_DROPS		10

static ssize_t moca_frame_drops_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;
	u32 rsp[MXL_EPHY_STATS_WORDS], req = 0;
	u64 drops;
	int ret;

	/* The firmware answers only once it has its configuration. */
	if (!READ_ONCE(priv->joined))
		return -ENODEV;

	mutex_lock(&priv->attr_lock);
	if (!mxl371x_cached_fresh(&priv->drops_c, MXL_MOCA_ATTR_MAX_AGE)) {
		ret = mxl371x_mbox_cmd(phydev,
				       MXL_MOCA_CMD_GET_EPHY_STATS & 0xffff,
				       &req, sizeof(req), rsp, ARRAY_SIZE(rsp),
				       MXL371X_MBOX_POLL_BOOT);
		if (ret >= 0 && ret < sizeof(rsp))
			ret = -EIO;
		if (ret >= 0)
			priv->drops = (u64)rsp[MXL_EPHY_STATS_DROPS + 1] << 32 |
				      rsp[MXL_EPHY_STATS_DROPS];
		mxl371x_cached_set(&priv->drops_c, min(ret, 0));
	}
	ret = priv->drops_c.err;
	drops = priv->drops;
	mutex_unlock(&priv->attr_lock);

	return ret ? ret : sysfs_emit(buf, "%llu\n", drops);
}
static DEVICE_ATTR_RO(moca_frame_drops);

static ssize_t moca_admission_status_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	return sysfs_emit(buf, "%u\n", priv->adm_status);
}
static DEVICE_ATTR_RO(moca_admission_status);

static ssize_t moca_link_resets_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	return sysfs_emit(buf, "%u\n", priv->link_resets);
}
static DEVICE_ATTR_RO(moca_link_resets);

/* Seconds the coax link has been up, 0 while it is down. */
static ssize_t moca_link_uptime_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;
	time64_t up = 0;

	if (priv->link_status == MOCA_LINK_UP)
		up = ktime_get_boottime_seconds() - priv->link_up_at;

	return sysfs_emit(buf, "%lld\n", (long long)up);
}
static DEVICE_ATTR_RO(moca_link_uptime);

/*
 * Link quality to every other node, for monitoring tools (collectd runs as
 * nobody and cannot use moca_cmd). One line per node, over all MoCA 2.5
 * channels: PHY rates summed (bit/s), receive and transmit power averaged
 * (dBm), receive SNR lowest and mean (dB). Profiles are local reads
 * (0x1010021 RX, 0x1010020 TX: [node, 0x21 | ch << 16, 0]); a node without a
 * MoCA 2.5 profile prints no values.
 */
#define MXL_MOCA_CMD_GET_TX_PROFILE	0x1010020
#define MXL_MOCA_CMD_GET_RX_PROFILE	0x1010021
#define MXL_MOCA_CMD_GET_M25_PHY_MISC	0x101007f
#define MXL_MOCA_PROFILE_M25		0x21
static ssize_t moca_link_quality_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;
	u32 *rsp, req[3];
	int n, ch, nch = 1, ret, len = 0;

	if (!priv->mbox_ready)
		return -ENODEV;
	if (priv->link_status != MOCA_LINK_UP)
		return 0;

	/* One reader at a time does the queries; the rest get its result. */
	mutex_lock(&priv->attr_lock);
	if (!priv->lq_text)
		priv->lq_text = devm_kmalloc(dev, PAGE_SIZE, GFP_KERNEL);
	if (priv->lq_text &&
	    mxl371x_cached_fresh(&priv->lq_c, MXL_MOCA_LQ_MAX_AGE)) {
		len = priv->lq_len;
		memcpy(buf, priv->lq_text, len);
		goto unlock;
	}

	rsp = kmalloc_array(MXL_MOCA_CMD_RSP_WORDS, sizeof(*rsp), GFP_KERNEL);
	if (!rsp) {
		len = -ENOMEM;
		goto unlock;
	}

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_GET_M25_PHY_MISC & 0xffff,
			       NULL, 0, rsp, MXL_MOCA_CMD_RSP_WORDS,
			       MXL371X_MBOX_POLL_STATUS);
	if (ret >= 16)
		nch = clamp_t(int, rsp[3], 1, 5);

	for (n = 0; n < MXL_MOCA_MAX_NODES; n++) {
		s64 rx_rate = 0, tx_rate = 0;
		int rx_pwr = 0, tx_pwr = 0, snr_sum = 0, snr_min = INT_MAX;
		int nrx = 0, ntx = 0;

		if (!(priv->active_nodes & BIT(n)) || n == priv->node_id)
			continue;

		for (ch = 0; ch < nch; ch++) {
			req[0] = n;
			req[1] = MXL_MOCA_PROFILE_M25 | (ch << 16);
			req[2] = 0;
			ret = mxl371x_mbox_cmd(phydev,
					       MXL_MOCA_CMD_GET_RX_PROFILE & 0xffff,
					       req, sizeof(req), rsp,
					       MXL_MOCA_CMD_RSP_WORDS,
					       MXL371X_MBOX_POLL_STATUS);
			if (ret >= 83 * 4 && rsp[0]) {
				int snr = (s32)rsp[82];

				rx_rate += rsp[15];
				rx_pwr += (s32)rsp[16];
				snr_sum += snr;
				snr_min = min(snr_min, snr);
				nrx++;
			}
			ret = mxl371x_mbox_cmd(phydev,
					       MXL_MOCA_CMD_GET_TX_PROFILE & 0xffff,
					       req, sizeof(req), rsp,
					       MXL_MOCA_CMD_RSP_WORDS,
					       MXL371X_MBOX_POLL_STATUS);
			if (ret >= 13 * 4 && rsp[0]) {
				tx_rate += rsp[12];
				tx_pwr += 5 - (int)min_t(u32, rsp[10], 30);
				ntx++;
			}
		}

		len += sysfs_emit_at(buf, len, "node%d", n);
		if (priv->node_guid_valid[n])
			len += sysfs_emit_at(buf, len, " guid=%pM", priv->node_guid[n]);
		if (nrx)
			len += sysfs_emit_at(buf, len,
				" rx_rate=%lld rx_power=%d snr_min=%d snr_avg=%d",
				rx_rate, DIV_ROUND_CLOSEST(rx_pwr, nrx), snr_min,
				DIV_ROUND_CLOSEST(snr_sum, nrx));
		if (ntx)
			len += sysfs_emit_at(buf, len, " tx_rate=%lld tx_power=%d",
				tx_rate, DIV_ROUND_CLOSEST(tx_pwr, ntx));
		len += sysfs_emit_at(buf, len, "\n");
	}

	kfree(rsp);
	if (priv->lq_text) {
		memcpy(priv->lq_text, buf, len);
		priv->lq_len = len;
		mxl371x_cached_set(&priv->lq_c, 0);
	}
unlock:
	mutex_unlock(&priv->attr_lock);
	return len;
}
static DEVICE_ATTR_RO(moca_link_quality);

/* Times the coax link went down since the driver loaded. */
static ssize_t moca_link_lost_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct mxl371x_priv *priv = to_phy_device(dev)->priv;

	return sysfs_emit(buf, "%u\n", priv->link_lost);
}
static DEVICE_ATTR_RO(moca_link_lost);

/*
 * MoCA Protected Setup, the coax push button.  A trigger starts a session that
 * pairs with whichever node was triggered within the walk time; the report then
 * says how it ended and, when the password moved, carries the new one.
 */
#define MXL_MOCA_CMD_MPS_TRIGGER	0x1010090
#define MXL_MOCA_CMD_MPS_REPORT		0x1010091
#define MXL_MOCA_CMD_MPS_STATE		0x1010092
#define MXL_MPS_OFF_VALID		0x04
#define MXL_MPS_OFF_PAIRED		0x05
#define MXL_MPS_OFF_PRIV_CHANGED	0x06
#define MXL_MPS_OFF_PB_NODE		0x07
#define MXL_MPS_OFF_NAME		0x08
#define MXL_MPS_NAME_LEN		32
#define MXL_MPS_OFF_PRIV_ENABLED	0x2d
#define MXL_MPS_OFF_PASSWORD		0x30
#define MXL_MPS_PASSWORD_LEN		20
#define MXL_MPS_OFF_EPASSWORD		0x44
#define MXL_MPS_EPASSWORD_LEN		64

static ssize_t moca_mps_trigger_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;
	u32 rsp;
	int ret;

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_MPS_TRIGGER & 0xffff,
			       NULL, 0, &rsp, 1, MXL371X_MBOX_POLL_BOOT);

	/* The session changes the state and the report: read them afresh. */
	mutex_lock(&priv->attr_lock);
	priv->mps_state_c.stamp = 0;
	priv->mps_report_c.stamp = 0;
	mutex_unlock(&priv->attr_lock);

	if (ret < 0)
		return ret;
	if (ret < sizeof(rsp))
		return -EIO;
	return rsp ? -EAGAIN : count;
}
static DEVICE_ATTR_WO(moca_mps_trigger);

static ssize_t moca_mps_state_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct phy_device *phydev = to_phy_device(dev);
	struct mxl371x_priv *priv = phydev->priv;
	u32 rsp;
	int ret;

	mutex_lock(&priv->attr_lock);
	if (!mxl371x_cached_fresh(&priv->mps_state_c, MXL_MOCA_ATTR_MAX_AGE)) {
		ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_MPS_STATE & 0xffff,
				       NULL, 0, &rsp, 1, MXL371X_MBOX_POLL_BOOT);
		if (ret >= 0 && ret < sizeof(rsp))
			ret = -EIO;
		if (ret >= 0)
			priv->mps_state = rsp;
		mxl371x_cached_set(&priv->mps_state_c, min(ret, 0));
	}
	ret = priv->mps_state_c.err;
	rsp = priv->mps_state;
	mutex_unlock(&priv->attr_lock);

	return ret ? ret : sysfs_emit(buf, "%s\n", rsp ? "paired" : "unpaired");
}
static DEVICE_ATTR_RO(moca_mps_state);

/* Word 0 is a number; the rest is bytes, big-endian within each word. */
static int mxl371x_mps_report(struct phy_device *phydev, u32 *type, u8 *b)
{
	struct mxl371x_priv *priv = phydev->priv;
	u32 rsp[MXL_MPS_REPORT_LEN / 4];
	int ret, i;

	mutex_lock(&priv->attr_lock);
	if (!mxl371x_cached_fresh(&priv->mps_report_c, MXL_MOCA_ATTR_MAX_AGE)) {
		ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_MPS_REPORT & 0xffff,
				       NULL, 0, rsp, ARRAY_SIZE(rsp),
				       MXL371X_MBOX_POLL_BOOT);
		if (ret >= 0 && ret < sizeof(rsp))
			ret = -EIO;
		if (ret >= 0) {
			priv->mps_report_type = rsp[0];
			for (i = 0; i < ARRAY_SIZE(rsp); i++)
				put_unaligned_be32(rsp[i],
						   priv->mps_report + i * 4);
		}
		mxl371x_cached_set(&priv->mps_report_c, min(ret, 0));
	}
	ret = priv->mps_report_c.err;
	if (!ret) {
		*type = priv->mps_report_type;
		memcpy(b, priv->mps_report, MXL_MPS_REPORT_LEN);
	}
	mutex_unlock(&priv->attr_lock);

	return ret;
}

static ssize_t moca_mps_report_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	u8 b[MXL_MPS_REPORT_LEN];
	u32 type;
	int ret;

	ret = mxl371x_mps_report(to_phy_device(dev), &type, b);
	if (ret)
		return ret;
	return sysfs_emit(buf, "type=0x%x valid=%u paired=%u privacy_changed=%u node=%u name=%.*s\n",
			  type, b[MXL_MPS_OFF_VALID], b[MXL_MPS_OFF_PAIRED],
			  b[MXL_MPS_OFF_PRIV_CHANGED], b[MXL_MPS_OFF_PB_NODE],
			  MXL_MPS_NAME_LEN, b + MXL_MPS_OFF_NAME);
}
static DEVICE_ATTR_RO(moca_mps_report);

static ssize_t moca_mps_privacy_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	u8 b[MXL_MPS_REPORT_LEN];
	u32 type;
	int ret;

	ret = mxl371x_mps_report(to_phy_device(dev), &type, b);
	if (ret)
		return ret;
	return sysfs_emit(buf, "enabled=%u\npassword=%.*s\nenhanced_password=%.*s\n",
			  b[MXL_MPS_OFF_PRIV_ENABLED],
			  MXL_MPS_PASSWORD_LEN, b + MXL_MPS_OFF_PASSWORD,
			  MXL_MPS_EPASSWORD_LEN, b + MXL_MPS_OFF_EPASSWORD);
}
static DEVICE_ATTR_ADMIN_RO(moca_mps_privacy);

/*
 * Apply all staged moca_cfg_* changes.  Writing here re-initialises the MoCA
 * SoC with the edited config (the "save" step); the coax link drops for a few
 * seconds while the firmware reloads and the node re-admits.
 */
static ssize_t moca_cfg_apply_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	int ret = mxl371x_reinit(to_phy_device(dev));

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(moca_cfg_apply);

static struct attribute *mxl371x_attrs[] = {
	&dev_attr_moca_link_status.attr,
	&dev_attr_moca_version.attr,
	&dev_attr_moca_phy_rate.attr,
	&dev_attr_moca_phy_rates.attr,
	&dev_attr_moca_nodes.attr,
	&dev_attr_moca_node_reset.attr,
	&dev_attr_moca_cmd.attr,
	&dev_attr_moca_node_id.attr,
	&dev_attr_moca_nc_node_id.attr,
	&dev_attr_moca_lof.attr,
	&dev_attr_moca_network_state.attr,
	&dev_attr_moca_active_nodes.attr,
	&dev_attr_moca_security_enabled.attr,
	&dev_attr_moca_soc_health.attr,
	&dev_attr_moca_chip_type.attr,
	&dev_attr_moca_fw_version.attr,
	&dev_attr_moca_guid.attr,
	&dev_attr_moca_frame_drops.attr,
	&dev_attr_moca_admission_status.attr,
	&dev_attr_moca_link_resets.attr,
	&dev_attr_moca_link_uptime.attr,
	&dev_attr_moca_link_lost.attr,
	&dev_attr_moca_link_quality.attr,
	&dev_attr_moca_mps_trigger.attr,
	&dev_attr_moca_mps_state.attr,
	&dev_attr_moca_mps_report.attr,
	&dev_attr_moca_mps_privacy.attr,
	/* editable boot config (re-admits on write) */
	&dev_attr_moca_cfg_lof.attr,
	&dev_attr_moca_cfg_preferred_nc.attr,
	&dev_attr_moca_cfg_network_search.attr,
	&dev_attr_moca_cfg_security_mode.attr,
	&dev_attr_moca_cfg_beacon_tx_power.attr,
	&dev_attr_moca_cfg_max_tx_power.attr,
	&dev_attr_moca_cfg_freq_band_mask.attr,
	&dev_attr_moca_cfg_password.attr,
	&dev_attr_moca_cfg_enhanced_password.attr,
	&dev_attr_moca_cfg_enhanced_privacy_mode.attr,
	&dev_attr_moca_cfg_network_name.attr,
	&moca_cfg_f_phy_margin.attr.attr,
	&moca_cfg_f_phy_margin_nper.attr.attr,
	&moca_cfg_f_phy_margin_vlper.attr.attr,
	&moca_cfg_f_tlp_min.attr.attr,
	&moca_cfg_f_tlp_max.attr.attr,
	&moca_cfg_f_num_channels.attr.attr,
	&moca_cfg_f_turbo_mode.attr.attr,
	&moca_cfg_f_policing_mode.attr.attr,
	&moca_cfg_f_retx_priority.attr.attr,
	&moca_cfg_f_tx_priority_per.attr.attr,
	&moca_cfg_f_tpc_mode.attr.attr,
	&moca_cfg_f_tpc_rate_50.attr.attr,
	&moca_cfg_f_mps_privacy_down.attr.attr,
	&moca_cfg_f_mps_privacy_receive.attr.attr,
	&moca_cfg_f_mps_unpaired_time.attr.attr,
	&moca_cfg_f_mps_walk_time.attr.attr,
	&moca_cfg_f_tpc_rate_nper.attr.attr,
	&moca_cfg_f_tpc_rate_vlper.attr.attr,
	&moca_cfg_f_lmo_mode.attr.attr,
	&moca_cfg_f_mii_pause_pri.attr.attr,
	&moca_cfg_f_strip_vlan_tag.attr.attr,
	&dev_attr_moca_cfg_rlapm_band_mask.attr,
	&dev_attr_moca_cfg_sapm_band_mask.attr,
	&dev_attr_moca_cfg_rlapm_profile.attr,
	&dev_attr_moca_cfg_sapm_profile.attr,
	&dev_attr_moca_cfg_apply.attr,
	NULL,
};

static const struct attribute_group mxl371x_attr_group = {
	.attrs = mxl371x_attrs,
};

static int mxl371x_get_device_info(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	u32 val;
	int ret;

	ret = mxl371x_read_mem32(phydev, SRE_PRODUCT_FAMILY_ID, &val);
	if (ret < 0)
		return ret;

	dev_info(dev, "Product Family ID: 0x%08x\n", val);

	ret = mxl371x_read_mem32(phydev, SRE_DEVICE_ID, &val);
	if (ret < 0)
		return ret;

	priv->device_id = val & 0xffff;
	priv->revision_id = (val >> SRE_REVISION_ID_OFFSET) & 0xffff;

	/* SRE_DEVICE_ID may read as 0 before firmware is loaded (indirect
	 * memory access addr_lo can't reach +4 offset pre-boot).  Fall back
	 * to the standard MDIO PHY ID, which the kernel already verified. */
	if (priv->device_id == 0x3710 || priv->device_id == 0x3711 ||
	    phydev->phy_id == MXL3710_PHY_ID || phydev->phy_id == MXL3711_PHY_ID) {
		priv->soc_chip_type = MXL_MOCA_SOC_TYPE_LEUCADIA;
		priv->fw_name = MXL371X_FW_LEUCADIA;
	} else {
		priv->soc_chip_type = MXL_MOCA_SOC_TYPE_CARDIFF;
		priv->fw_name = MXL371X_FW_CARDIFF;
	}

	snprintf(priv->soc_version, sizeof(priv->soc_version),
		 "%s Device 0x%04x Rev 0x%04x",
		 priv->soc_chip_type == MXL_MOCA_SOC_TYPE_LEUCADIA ?
		 "Leucadia" : "Cardiff", priv->device_id, priv->revision_id);

	dev_info(dev, "%s\n", priv->soc_version);

	return 0;
}

/*
 * Finalize the mailbox region after the boot handshake: the running firmware
 * has published a layout word at MBOX_LAYOUT_REG from which
 * the command/response addresses are derived.  Must be called with HOST_MBOX
 * still holding the ack magic; it releases the handshake cell on success.
 */
static int mxl371x_mbox_init(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	u32 layout, hi, rsp_res;
	int ret;

	ret = mxl371x_read_mem32(phydev, MXL371X_MBOX_LAYOUT_REG, &layout);
	if (ret < 0)
		return ret;

	hi = layout >> 16;
	if (hi <= 0xc || hi > 0x4000) {
		dev_warn(dev, "Mailbox layout word invalid (0x%08x)\n", layout);
		return -EIO;
	}

	rsp_res = hi + MXL371X_HOST_MBOX;
	priv->mbox_cmdid_addr     = MXL371X_MBOX_CMDID_REG;
	priv->mbox_cmdstart_addr  = MXL371X_MBOX_CMDSTART_REG;
	priv->mbox_rsp_res_addr   = rsp_res;
	priv->mbox_rsp_start_addr = ALIGN(rsp_res + 4, 8);
	priv->mbox_cmd_byte_max   = hi - 0xc;

	/* Release the handshake cell so the SoC treats the mailbox as idle. */
	ret = mxl371x_write_mem32(phydev, MXL371X_HOST_MBOX, 0);
	if (ret < 0) {
		dev_warn(dev, "Mailbox handshake clear failed: %d\n", ret);
		return ret;
	}
	priv->mbox_ready = true;

	dev_info(dev,
		 "Mailbox ready (layout 0x%08x: cmd@0x%08x rsp@0x%08x/0x%08x max %u)\n",
		 layout, priv->mbox_cmdstart_addr, priv->mbox_rsp_res_addr,
		 priv->mbox_rsp_start_addr, priv->mbox_cmd_byte_max);
	return 0;
}

/*
 * Send one mailbox command and collect its response.  payload/rsp are arrays
 * of 32-bit SoC words.  Returns the response length in bytes (>= 0) or a
 * negative errno.
 */
static int __mxl371x_mbox_cmd(struct phy_device *phydev, u16 cmd_id,
			      const u32 *payload, u32 payload_len,
			      u32 *rsp, u32 rsp_max_words, u32 poll_retries)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	u32 v = 0, words, i, rsp_len, status;
	int ret;

	if (!priv->mbox_ready)
		return -ENODEV;
	if ((payload_len & 3) || payload_len > priv->mbox_cmd_byte_max)
		return -EINVAL;

	/*
	 * Drain any residue left by a previously abandoned (timed-out) command
	 * so one timeout does not wedge the mailbox.  Holding mbox_lock makes us
	 * the sole host accessor, so a non-zero cmd-id/response here is stale.
	 */
	ret = mxl371x_read_mem32(phydev, priv->mbox_cmdid_addr, &v);
	if (ret < 0)
		return ret;
	if (v != 0)
		mxl371x_write_mem32(phydev, priv->mbox_cmdid_addr, 0);
	ret = mxl371x_read_mem32(phydev, priv->mbox_rsp_res_addr, &v);
	if (ret < 0)
		return ret;
	if (v != 0)
		mxl371x_write_mem32(phydev, priv->mbox_rsp_res_addr, 0);

	/* Write the command payload, publish the id+length, ring the doorbell. */
	words = payload_len / 4;
	for (i = 0; i < words; i++) {
		ret = mxl371x_write_mem32(phydev,
					  priv->mbox_cmdstart_addr + i * 4,
					  payload[i]);
		if (ret < 0)
			return ret;
	}
	ret = mxl371x_write_mem32(phydev, priv->mbox_cmdid_addr,
				  cmd_id | (payload_len << 16));
	if (ret < 0)
		return ret;
	ret = mxl371x_write_mem32(phydev, MXL371X_MBOX_DOORBELL_REG,
				  MXL371X_MBOX_DOORBELL_VAL);
	if (ret < 0)
		return ret;

	for (i = 0; i < poll_retries; i++) {
		ret = mxl371x_read_mem32(phydev, priv->mbox_rsp_res_addr, &v);
		if (ret < 0)
			return ret;
		status = v & 0xffff;
		if (status == MXL371X_MBOX_RSP_NONE) {
			msleep(10);
			continue;
		}
		if (status == MXL371X_MBOX_RSP_OK)
			break;
		mxl371x_write_mem32(phydev, priv->mbox_rsp_res_addr, 0);
		dev_warn(dev, "Mailbox cmd 0x%04x failed (status 0x%04x)\n",
			 cmd_id, status);
		return status == MXL371X_MBOX_RSP_UNKNOWN_CMD ? -EOPNOTSUPP : -EIO;
	}
	if (i == poll_retries) {
		dev_warn(dev, "Mailbox cmd 0x%04x timed out\n", cmd_id);
		/* Abandon cleanly so the next command is not blocked by residue. */
		mxl371x_write_mem32(phydev, priv->mbox_cmdid_addr, 0);
		mxl371x_write_mem32(phydev, priv->mbox_rsp_res_addr, 0);
		return -ETIMEDOUT;
	}

	rsp_len = v >> 16;
	words = rsp_len / 4;
	if (rsp && words) {
		u32 n = min(words, rsp_max_words);

		for (i = 0; i < n; i++) {
			ret = mxl371x_read_mem32(phydev,
						 priv->mbox_rsp_start_addr + i * 4,
						 &rsp[i]);
			if (ret < 0)
				break;
		}
	}

	/* Acknowledge by clearing the response-result word. */
	mxl371x_write_mem32(phydev, priv->mbox_rsp_res_addr, 0);

	/* A response read only in part is no response: callers go by the length. */
	return ret < 0 ? ret : rsp_len;
}

/* Serialize whole mailbox transactions: the SoC has a single command slot. */
static int mxl371x_mbox_cmd(struct phy_device *phydev, u16 cmd_id,
			    const u32 *payload, u32 payload_len,
			    u32 *rsp, u32 rsp_max_words, u32 poll_retries)
{
	struct mxl371x_priv *priv = phydev->priv;
	int ret;

	mutex_lock(&priv->mbox_lock);
	ret = __mxl371x_mbox_cmd(phydev, cmd_id, payload, payload_len,
				 rsp, rsp_max_words, poll_retries);
	mutex_unlock(&priv->mbox_lock);
	return ret;
}

/*
 * Take the mailbox away before the SoC is reset.  A command in flight keeps
 * reading and clearing its response word, which lies in the window the
 * firmware is then uploaded to: wait for it to finish, and have every later
 * one fail until the new firmware has published its mailbox.
 */
static void mxl371x_mbox_down(struct mxl371x_priv *priv)
{
	mutex_lock(&priv->mbox_lock);
	priv->mbox_ready = false;
	mutex_unlock(&priv->mbox_lock);
}

/*
 * Query the running firmware build string over the mailbox (GET_IMAGE_INFO,
 * cmd 0x1010002).  Zero-payload, no config required -- this is the first real
 * mailbox round-trip and proves the command path works.
 */
static void mxl371x_query_fw_version(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	u32 rsp[MXL_MOCA_IMAGE_INFO_RSP_LEN / 4] = {};
	int ret, i;

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_GET_IMAGE_INFO & 0xffff,
			       NULL, 0, rsp, ARRAY_SIZE(rsp),
			       MXL371X_MBOX_POLL_BOOT);
	if (ret < 0) {
		dev_info(dev, "Firmware image-info query failed: %d\n", ret);
		return;
	}

	/* The response words hold an ASCII version string (big-endian per word);
	 * lay them out as bytes so socVerStr at offset 0x38 reads correctly. */
	for (i = 0; i < ARRAY_SIZE(rsp); i++)
		*(__be32 *)&rsp[i] = cpu_to_be32(rsp[i]);

	if (ret >= 0x38) {
		char *ver = (char *)rsp + 0x38;
		/* Bound the copy to the bytes the SoC actually returned so a
		 * non-NUL-terminated field can't over-read the stack buffer. */
		size_t avail = min_t(size_t, (size_t)ret, sizeof(rsp)) - 0x38;

		strscpy(priv->fw_version, ver,
			min(sizeof(priv->fw_version), avail + 1));
		dev_info(dev, "MoCA firmware version: %s\n", priv->fw_version);
	}
}

/*
 * Push the MoCA boot configuration and admit the node to the network: load the
 * per-board config blobs, pack the four parameter payloads from them, send
 * those, then InitStart.  InitParamV2 carries the per-device GUID.  All over
 * the mailbox.
 */
/*
 * Config blob file names, in mxl371x_cfg_blobs order.  They are loaded by plain
 * name from the firmware search path (/lib/firmware), the same location as the
 * SoC ELF.  The board-specific blob set is selected at build time (the device's
 * firmware package installs its blobs there), so the driver carries no
 * board-variant knowledge.
 */
static const char * const mxl371x_blob_names[] = {
	"clink.bin", "mcast.bin", "rlapm.bin", "endet.bin",
	"sapm.bin", "rssi.bin", "platform.bin",
};

/*
 * Pack the four boot-config payloads from the retained blobs (clink reflects
 * any moca_cfg_* edits) and send them, then InitStart to (re-)admit the node.
 * Used both at init and for live reconfiguration; the caller serializes it.
 */
static int mxl371x_apply_config(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	struct mxl371x_payloads *pl;
	u32 rsp[MXL_MOCA_INIT_START_RSP_LEN / 4];
	int ret;

	if (!priv->cfg_ready)
		return -ENODEV;

	pl = kmalloc(sizeof(*pl), GFP_KERNEL);
	if (!pl)
		return -ENOMEM;

	/* Snapshot the editable config under cfg_lock; the long mailbox sends
	 * below run without it, so concurrent moca_cfg_* reads/writes are not
	 * blocked for the duration of the apply. */
	mutex_lock(&priv->cfg_lock);
	ret = mxl371x_pack_payloads(&priv->cfg_blobs, priv->cfg_guid_hi,
				    priv->cfg_guid_lo, pl);
	/* The privacy setting the chip is about to run with. */
	priv->security_enabled = priv->clink_cfg[MXL_CLINK_OFF_SECMODE] != 0;
	mutex_unlock(&priv->cfg_lock);
	if (ret) {
		dev_warn(dev, "MoCA config blobs malformed (%d)\n", ret);
		goto out;
	}

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_INIT_PARAM_V2 & 0xffff,
			       pl->v2, pl->v2_len, NULL, 0,
			       MXL371X_MBOX_POLL_BOOT);
	if (ret < 0)
		goto fail;

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_RLAPM_V2 & 0xffff,
			       pl->rlapm, pl->rlapm_len, NULL, 0,
			       MXL371X_MBOX_POLL_BOOT);
	if (ret < 0)
		goto fail;

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_SAPM_V2 & 0xffff,
			       pl->sapm, pl->sapm_len, NULL, 0,
			       MXL371X_MBOX_POLL_BOOT);
	if (ret < 0)
		goto fail;

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_INIT_PARAM_V25 & 0xffff,
			       pl->v25, pl->v25_len, NULL, 0,
			       MXL371X_MBOX_POLL_BOOT);
	if (ret < 0)
		goto fail;

	dev_info(dev, "MoCA boot config sent; admitting node\n");

	ret = mxl371x_mbox_cmd(phydev, MXL_MOCA_CMD_INIT_START & 0xffff,
			       NULL, 0, rsp, ARRAY_SIZE(rsp),
			       MXL371X_MBOX_POLL_BOOT);
	if (ret < 0)
		goto fail;

	/* rsp word[0] (socGetStatusRsp.status): non-zero = system started. */
	if (ret >= 4 && rsp[0] == 0) {
		dev_warn(dev, "MoCA system start not admitted (status 0)\n");
		ret = -EAGAIN;
		goto out;
	}
	dev_info(dev, "MoCA system started\n");
	ret = 0;
	goto out;

fail:
	dev_warn(dev, "MoCA config sequence failed: %d\n", ret);
out:
	kfree(pl);
	return ret;
}

/*
 * Load the config blobs once and retain private copies so the boot config can
 * be repacked and re-sent later (live reconfiguration).  The GUID is derived
 * once here; clink stays editable in place via the moca_cfg_* attrs.  This
 * does not need the SoC: with the blobs retained a re-init can bring up a
 * firmware that failed to start.
 */
static int mxl371x_load_blobs(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	const struct firmware *fws[ARRAY_SIZE(mxl371x_blob_names)] = {};
	/* One slot per blob, in the same order as mxl371x_blob_names. */
	struct mxl371x_blob *blob[] = {
		&priv->cfg_blobs.clink, &priv->cfg_blobs.mcast,
		&priv->cfg_blobs.rlapm, &priv->cfg_blobs.endet,
		&priv->cfg_blobs.sapm,  &priv->cfg_blobs.rssi,
		&priv->cfg_blobs.platform,
	};
	int ret, i;

	BUILD_BUG_ON(ARRAY_SIZE(blob) != ARRAY_SIZE(mxl371x_blob_names));

	for (i = 0; i < ARRAY_SIZE(mxl371x_blob_names); i++) {
		ret = request_firmware(&fws[i], mxl371x_blob_names[i], dev);
		if (ret) {
			dev_warn(dev, "missing MoCA config blob %s: %d\n",
				 mxl371x_blob_names[i], ret);
			goto release;
		}
		blob[i]->data = devm_kmemdup(dev, fws[i]->data, fws[i]->size,
					     GFP_KERNEL);
		if (!blob[i]->data) {
			ret = -ENOMEM;
			goto release;
		}
		blob[i]->len = fws[i]->size;
	}
	/*
	 * The moca_cfg_* attributes index the copies at fixed offsets once
	 * cfg_ready is set, so a short blob must never get that far.
	 */
	if (!mxl371x_blobs_valid(&priv->cfg_blobs)) {
		dev_warn(dev, "MoCA config blobs malformed (too short)\n");
		ret = -EINVAL;
		goto release;
	}
	/* clink is the editable blob; keep a writable handle to its copy. */
	priv->clink_cfg = (u8 *)priv->cfg_blobs.clink.data;

	mxl371x_derive_guid(phydev, &priv->cfg_guid_hi, &priv->cfg_guid_lo);
	priv->cfg_ready = true;
	ret = 0;

release:
	for (i = 0; i < ARRAY_SIZE(mxl371x_blob_names); i++) {
		release_firmware(fws[i]);
		/* No config without all of them: drop the copies made so far. */
		if (!priv->cfg_ready) {
			devm_kfree(dev, blob[i]->data);
			blob[i]->data = NULL;
			blob[i]->len = 0;
		}
	}
	return ret;
}

static int mxl371x_load_firmware(struct phy_device *phydev, bool force)
{
	struct mxl371x_priv *priv = phydev->priv;
	const struct firmware *fw;
	struct device *dev = &phydev->mdio.dev;
	const struct elf32_hdr *ehdr;
	u32 phoff, phnum, phentsize, i;
	u32 *chunk = NULL;
	int ret;

	/*
	 * Skip only a firmware this driver started and can talk to.  One that
	 * was left running by a warm boot is loaded again: the mailbox layout
	 * is published in the boot handshake alone, and without the mailbox
	 * the config cannot be sent and the link would read down for good.
	 * A forced reload (live reconfiguration) tears the running firmware
	 * down and re-downloads so the new config applies.
	 */
	if (!force && priv->fw_loaded && priv->mbox_ready)
		return 0;

	dev_info(dev, "Loading firmware %s...\n", priv->fw_name);

	ret = request_firmware(&fw, priv->fw_name, dev);
	priv->fw_missing = ret == -ENOENT;
	if (ret) {
		dev_err(dev, "Failed to load firmware: %d\n", ret);
		return ret;
	}

	if (fw->size < sizeof(*ehdr) || fw->size > MXL371X_MAX_FW_SIZE) {
		dev_err(dev, "Invalid firmware size: %zu\n", fw->size);
		ret = -EINVAL;
		goto release_fw;
	}

	/*
	 * The firmware is a 32-bit big-endian ARM ELF image.  Each PT_LOAD
	 * segment must be copied to its physical address (normalised into the
	 * 0x0c400000 load window), with every 32-bit word byte-swapped to SoC
	 * order.  An earlier version wrote the raw file (ELF headers and all) to
	 * address 0, so the CPU found no code at its 0x0c400000 entry point and
	 * never started.
	 */
	ehdr = (const struct elf32_hdr *)fw->data;
	if (memcmp(ehdr->e_ident, ELFMAG, SELFMAG) ||
	    ehdr->e_ident[EI_CLASS] != ELFCLASS32 ||
	    ehdr->e_ident[EI_DATA] != ELFDATA2MSB) {
		dev_err(dev, "Firmware is not a 32-bit big-endian ELF image\n");
		ret = -EINVAL;
		goto release_fw;
	}

	phoff = be32_to_cpu(ehdr->e_phoff);
	phnum = be16_to_cpu(ehdr->e_phnum);
	phentsize = be16_to_cpu(ehdr->e_phentsize);

	if (phentsize < sizeof(struct elf32_phdr) ||
	    phoff + phnum * phentsize > fw->size) {
		dev_err(dev, "Invalid ELF program headers\n");
		ret = -EINVAL;
		goto release_fw;
	}

	chunk = kmalloc(MXL371X_FW_CHUNK_BYTES, GFP_KERNEL);
	if (!chunk) {
		ret = -ENOMEM;
		goto release_fw;
	}

	/*
	 * Hardware reset first: assert the reset line, hold, release.  This
	 * brings the comms-CPU out of its held-in-
	 * reset state so it can run the image we download; without it the SW
	 * reset alone never starts the CPU.
	 *
	 * The reset GPIO is owned by the MDIO core (claimed from the PHY node's
	 * reset-gpios), so we drive it through phy_device_reset() rather than
	 * requesting it ourselves.  Assert (1) then deassert (0) to force a real
	 * pulse; hold/settle timing comes from reset-assert-us/reset-deassert-us
	 * in the DT.
	 */
	dev_info(dev, "SoC hardware reset\n");
	phy_device_reset(phydev, 1);	/* assert */
	msleep(10);
	phy_device_reset(phydev, 0);	/* deassert */
	msleep(50);

	/* Software reset (Leucadia path). */
	ret = mxl371x_write_mem32(phydev, MXL371X_SOC_SWRESET_REG,
				  MXL371X_SOC_SWRESET_VAL);
	if (ret < 0) {
		dev_err(dev, "Failed to reset SoC: %d\n", ret);
		goto free_chunk;
	}
	msleep(50);
	{
		u32 v;

		if (mxl371x_read_mem32(phydev, MXL371X_SOC_SWRESET_DONE_REG,
				       &v) == 0 && v != MXL371X_SOC_SWRESET_DONE_VAL)
			dev_warn(dev, "SW reset unconfirmed (0x%08x != 0x%08x)\n",
				 v, MXL371X_SOC_SWRESET_DONE_VAL);
	}

	dev_info(dev, "Uploading firmware...\n");
	for (i = 0; i < phnum; i++) {
		const struct elf32_phdr *phdr =
			(const struct elf32_phdr *)(fw->data + phoff +
						    i * phentsize);
		u32 type   = be32_to_cpu(phdr->p_type);
		u32 off    = be32_to_cpu(phdr->p_offset);
		u32 filesz = be32_to_cpu(phdr->p_filesz);
		u32 paddr  = be32_to_cpu(phdr->p_paddr);
		u32 dst, done;

		if (type != PT_LOAD || filesz == 0)
			continue;

		if (off > fw->size || filesz > fw->size - off) {
			dev_err(dev, "Segment %u exceeds firmware size\n", i);
			ret = -EINVAL;
			goto free_chunk;
		}

		dst = (paddr & MXL371X_FW_LOAD_MASK) | MXL371X_FW_LOAD_BASE;
		dev_info(dev, "Segment %u: %u bytes -> 0x%08x\n", i, filesz, dst);

		for (done = 0; done < filesz; ) {
			u32 bytes = min_t(u32, MXL371X_FW_CHUNK_BYTES,
					  filesz - done);
			u32 words = (bytes + 3) / 4;
			u32 w;

			for (w = 0; w < words; w++) {
				u32 o = off + done + w * 4;
				u32 b0, b1, b2, b3;

				b0 = fw->data[o];
				b1 = (o + 1 < off + filesz) ? fw->data[o + 1] : 0;
				b2 = (o + 2 < off + filesz) ? fw->data[o + 2] : 0;
				b3 = (o + 3 < off + filesz) ? fw->data[o + 3] : 0;
				/* SoC word order is the big-endian read (ntohl). */
				chunk[w] = (b0 << 24) | (b1 << 16) |
					   (b2 << 8) | b3;
			}

			ret = mxl371x_turbo_write_block(phydev, dst + done,
							chunk, words);
			if (ret < 0) {
				dev_err(dev, "Segment %u upload failed at +%u: %d\n",
					i, done, ret);
				goto free_chunk;
			}

			done += words * 4;
			usleep_range(1000, 2000);
		}
	}

	dev_info(dev, "Firmware upload complete\n");

	/*
	 * Confirm the CPU actually booted using the mailbox handshake: write the
	 * request magic to HOST_MBOX and wait for the running firmware to echo the
	 * ack magic.  FW_STATUS_REG proved unreliable, so it is not trusted here.
	 */
	dev_info(dev, "Booting firmware (mailbox handshake)...\n");
	msleep(200);
	/* Write the request magic, then kick + release the CPU (Leucadia
	 * boot sequence: 0x0c107804=0 then 0x0c107004=0xa). */
	mxl371x_write_mem32(phydev, MXL371X_HOST_MBOX, MXL371X_MBOX_REQ);
	mxl371x_write_mem32(phydev, MXL371X_BOOT_KICK_REG, 0);
	mxl371x_write_mem32(phydev, MXL371X_BOOT_RUN_REG, MXL371X_BOOT_RUN_VAL);

	{
		u32 v, last = MXL371X_MBOX_REQ;

		for (i = 0; i < 2001; i++) {	/* poll up to 0x7d1 times @ 1ms */
			if (mxl371x_read_mem32(phydev, MXL371X_HOST_MBOX, &v) == 0) {
				last = v;
				/*
				 * We wrote the sentinel after download, so the
				 * only thing that can change HOST_MBOX is the SoC
				 * CPU executing -- any change means it booted.
				 * (0/0xffffffff are treated as bus noise.)
				 */
				if (v != MXL371X_MBOX_REQ && v != 0 &&
				    v != 0xffffffff) {
					dev_info(dev, "Firmware started (mailbox 0x%08x)\n",
						 v);
					priv->fw_loaded = true;
					/*
					 * Finalize the mailbox region and do a
					 * first real command round-trip (read
					 * the firmware build string).  Only when
					 * the SoC echoed the genuine ack magic.
					 */
					if ((v == MXL371X_MBOX_ACK ||
					     v == MXL371X_MBOX_ACK2) &&
					    mxl371x_mbox_init(phydev) == 0)
						mxl371x_query_fw_version(phydev);
					ret = 0;
					goto free_chunk;
				}
			}
			usleep_range(1000, 2000);
		}

		dev_err(dev, "Firmware did not start (mailbox stuck at 0x%08x); reset/boot incomplete\n",
			last);
		ret = -ETIMEDOUT;
	}

free_chunk:
	kfree(chunk);
release_fw:
	release_firmware(fw);
	return ret;
}

/*
 * Apply the staged configuration: a running MoCA SoC rejects boot-config
 * commands, so the only way to apply a moca_cfg_* change is a full
 * re-initialisation -- tear the firmware down, reload it, and re-send the
 * config repacked from the (edited) retained blobs, then re-admit.  The coax
 * link drops for the duration.  apply_lock serialises concurrent re-inits;
 * cfg_lock is taken only briefly (inside apply_config) to snapshot the config,
 * so it is not held across the multi-second firmware reload.
 */
static int __mxl371x_reinit(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	int ret = -EIO, attempt;

	lockdep_assert_held(&priv->apply_lock);
	dev_info(dev, "Applying MoCA config: re-initialising SoC\n");
	priv->joined = false;
	priv->soc_off = false;
	/* Cleared before the config is read, so a later edit marks it again. */
	priv->cfg_stale = false;

	/* Quiesce the status poll so it does not race the re-init mailbox use. */
	cancel_delayed_work_sync(&priv->stats_poll);

	/* Reloading the firmware drops the coax link. */
	if (priv->link_status == MOCA_LINK_UP) {
		priv->link_status = MOCA_LINK_DOWN;
		priv->link_lost++;
	}

	/* The boot path can occasionally fail to start the CPU; retry once so a
	 * transient glitch does not leave MoCA torn down. */
	for (attempt = 0; attempt < 2; attempt++) {
		priv->fw_loaded = false;
		mxl371x_mbox_down(priv);
		ret = mxl371x_load_firmware(phydev, true);
		if (ret == 0 && priv->mbox_ready)
			break;
		dev_warn(dev, "SoC re-init attempt %d failed (%d)\n",
			 attempt + 1, ret);
	}

	if (ret < 0 || !priv->mbox_ready) {
		dev_err(dev, "SoC re-init failed; MoCA management down -- reflash or re-apply\n");
		if (ret == 0)
			ret = -EIO;
		goto out;
	}

	ret = mxl371x_apply_config(phydev);
	if (ret == 0) {
		priv->joined = true;
		mxl371x_read_moca_status(phydev);
	}

out:
	/*
	 * The SoC was reset as at boot, and the boot path sets the host
	 * interface mode up after that reset: do the same.  Nothing is written
	 * when the mode register kept its value.
	 */
	if (mxl371x_config_sgmii(phydev) < 0)
		dev_err(dev, "SGMII configuration failed after the re-init\n");

	schedule_delayed_work(&priv->stats_poll, HZ);
	return ret;
}

static int mxl371x_reinit(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	int ret = 0;

	/* cfg_ready latches true once at probe and is never cleared. */
	if (!priv->cfg_ready)
		return -ENODEV;

	mutex_lock(&priv->apply_lock);
	if (priv->started) {
		ret = __mxl371x_reinit(phydev);
	} else {
		/* Off the coax, or about to be: the next ifup sends the config. */
		priv->cfg_stale = true;
		dev_info(&phydev->mdio.dev,
			 "Interface down: the MoCA config applies at the next ifup\n");
	}
	mutex_unlock(&priv->apply_lock);
	return ret;
}

/*
 * Follow the interface: join the coax when it is up, leave when it is down.
 * phylib starts and stops a PHY under locks the RTNL holders wait for, and a
 * join takes seconds, hence a work item. It looks at what is wanted now, not
 * at what queued it.
 */
static void mxl371x_coax_work(struct work_struct *work)
{
	struct mxl371x_priv *priv = container_of(work, struct mxl371x_priv,
						 coax_work.work);
	struct phy_device *phydev = priv->phydev;
	struct device *dev = &phydev->mdio.dev;

	mutex_lock(&priv->apply_lock);

	/* The bring-up is still to run, and looks at started itself. */
	if (!priv->bringup_done)
		goto out;

	if (priv->started) {
		if (priv->joined && !priv->cfg_stale)
			goto out;

		cancel_delayed_work_sync(&priv->stats_poll);
		if (priv->joined || !priv->fw_loaded || !priv->mbox_ready) {
			/* Without the config blobs there is nothing to send. */
			if (priv->cfg_ready)
				__mxl371x_reinit(phydev);
			goto out;
		}

		/* The first ifup: the firmware runs and waits for its config. */
		priv->cfg_stale = false;
		if (mxl371x_apply_config(phydev) < 0) {
			dev_warn(dev, "MoCA boot config not applied; trying again later\n");
			schedule_delayed_work(&priv->recover_work,
					      MXL_MOCA_RECOVER_RETRY);
		} else {
			priv->joined = true;
			mxl371x_read_moca_status(phydev);
		}
		schedule_delayed_work(&priv->stats_poll, HZ);
	} else if (!priv->soc_off) {
		dev_info(dev, "Interface down: leaving the coax\n");
		cancel_delayed_work_sync(&priv->stats_poll);
		priv->link_status = MOCA_LINK_DOWN;
		priv->active_nodes = 0;
		priv->joined = false;
		priv->fw_loaded = false;
		mxl371x_mbox_down(priv);
		/*
		 * The software reset stops the firmware on a board without a
		 * reset line; with one the SoC is held in reset.
		 */
		if (mxl371x_write_mem32(phydev, MXL371X_SOC_SWRESET_REG,
					MXL371X_SOC_SWRESET_VAL) < 0)
			dev_warn(dev, "SoC software reset failed\n");
		phy_device_reset(phydev, 1);
		priv->soc_off = true;
	}

out:
	mutex_unlock(&priv->apply_lock);
}

/* Detect current SGMII/HSGMII configuration from hardware */
static int mxl371x_detect_sgmii_mode(struct phy_device *phydev, u8 *detected_mode)
{
	struct device *dev = &phydev->mdio.dev;
	int ret;
	u16 val;

	/* Read current SGMII configuration from hardware */
	ret = phy_read_paged(phydev, MXL371X_SGMII_CTRL, 0x10);
	if (ret < 0) {
		dev_err(dev, "Failed to read SGMII config: %d\n", ret);
		return ret;
	}

	val = ret & MXL371X_SGMII_MODE_MASK;

	switch (val) {
	case MXL371X_SGMII_MODE_SGMII:
		*detected_mode = MXL371X_SGMII_MODE_SGMII;
		dev_info(dev, "Detected SGMII mode (1000Mbps)\n");
		break;

	case MXL371X_SGMII_MODE_HSGMII:
		*detected_mode = MXL371X_SGMII_MODE_HSGMII;
		dev_info(dev, "Detected HSGMII mode (2500Mbps)\n");
		break;

	case MXL371X_SGMII_MODE_1000BASE_X:
		*detected_mode = MXL371X_SGMII_MODE_1000BASE_X;
		dev_info(dev, "Detected 1000BASE-X mode\n");
		break;

	default:
		dev_warn(dev, "Unknown SGMII mode: 0x%02x\n", val);
		return -EINVAL;
	}

	return 0;
}

static int mxl371x_config_sgmii(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	int ret;
	u8 mode;
	bool mode_set = false;

	/* 1. Try to use interface mode from device tree */
	switch (phydev->interface) {
	case PHY_INTERFACE_MODE_SGMII:
		mode = MXL371X_SGMII_MODE_SGMII;
		phydev->speed = SPEED_1000;
		mode_set = true;
		dev_info(dev, "Using SGMII mode from device tree (1000Mbps)\n");
		break;

	/* PHY_INTERFACE_MODE_HSGMII is not a mainline phy_interface_t. Our
	 * 6.12 kernel tree patches it in; the 6.18 tree dropped it again and
	 * expresses HSGMII as a SerDes lane property instead. The 2500BASEX
	 * case below covers that tree, so the alias is simply left out there
	 * rather than failing the build.
	 */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 13, 0)
	case PHY_INTERFACE_MODE_HSGMII:
#endif
	case PHY_INTERFACE_MODE_2500BASEX:
		/* HSGMII is the MoCA backhaul's true 2.5G SGMII mode; the
		 * switch SerDes is brought up in the matching HISGMII PCS.
		 * 2500BASEX is accepted as an alias for boards that can't yet
		 * express HSGMII in phy-mode. */
		mode = MXL371X_SGMII_MODE_HSGMII;
		phydev->speed = SPEED_2500;
		mode_set = true;
		dev_info(dev, "Using HSGMII mode from device tree (2500Mbps)\n");
		break;

	case PHY_INTERFACE_MODE_1000BASEX:
		mode = MXL371X_SGMII_MODE_1000BASE_X;
		phydev->speed = SPEED_1000;
		mode_set = true;
		dev_info(dev, "Using 1000BASE-X mode from device tree\n");
		break;

	default:
		/* 2. Try to detect current hardware configuration (warm boot) */
		ret = mxl371x_detect_sgmii_mode(phydev, &mode);
		if (ret == 0) {
			/* Successfully detected existing mode */
			mode_set = true;
			dev_info(dev, "Using detected hardware configuration\n");

			/* Set speed based on detected mode */
			if (mode == MXL371X_SGMII_MODE_HSGMII)
				phydev->speed = SPEED_2500;
			else
				phydev->speed = SPEED_1000;
		}
		break;
	}

	/* 3. If still not set, make an educated guess */
	if (!mode_set) {
		dev_warn(dev, "No device tree phy-mode and detection failed\n");
		dev_info(dev, "Defaulting to SGMII @ 1000Mbps\n");

		mode = MXL371X_SGMII_MODE_SGMII;
		phydev->speed = SPEED_1000;

		/* Could also check MoCA version as fallback:
		 * if (priv->moca_version >= MOCA_VER_2_5) {
		 * mode = MXL371X_SGMII_MODE_HSGMII;
		 * phydev->speed = SPEED_2500;
		 * }
		 */
	}

	/* Configure the SGMII interface */
	ret = phy_modify_paged(phydev, MXL371X_SGMII_CTRL, 0x10,
			       MXL371X_SGMII_MODE_MASK, mode);
	if (ret < 0) {
		dev_err(dev, "Failed to configure SGMII mode: %d\n", ret);
		return ret;
	}

	/* DIAG: read the host-interface mode register back so we can confirm
	 * (in dmesg) the MXL actually latched HSGMII (0x03) and didn't revert. */
	{
		int rb = phy_read_paged(phydev, MXL371X_SGMII_CTRL, 0x10);

		dev_info(dev, "DIAG SGMII_CTRL(0xa000/0x10) readback=0x%04x wrote_mode=0x%02x\n",
			 rb, mode);
	}

	phydev->duplex = DUPLEX_FULL;
	priv->backhaul_speed = phydev->speed;
	dev_info(dev, "Configured %s @ %dMbps\n",
		 mode == MXL371X_SGMII_MODE_HSGMII ? "HSGMII" :
		 mode == MXL371X_SGMII_MODE_1000BASE_X ? "1000BASE-X" : "SGMII",
		 phydev->speed);

	return 0;
}

/*
 * Bring the MoCA SoC up: upload the firmware (about 10 s over MDIO on a cold
 * boot), push the boot configuration, then set up the SGMII/HSGMII host
 * interface, which the SoC reset of the upload would otherwise undo. Runs
 * from a work item so that the PHY probe, and with it the switch and the
 * whole boot, does not wait for the upload; until it is done the coax link
 * reads down. apply_lock keeps it apart from a live re-init.
 */
static void mxl371x_fw_work(struct work_struct *work)
{
	struct mxl371x_priv *priv = container_of(work, struct mxl371x_priv, fw_work);
	struct phy_device *phydev = priv->phydev;
	struct device *dev = &phydev->mdio.dev;
	bool again = priv->brought_up;
	int ret, attempt;
	u32 rsp[MXL_MOCA_SOC_STATUS_RSP_LEN / 4];

	mutex_lock(&priv->apply_lock);

	/*
	 * Not the first time: phylib initialised the PHY again, after a
	 * detach (which holds the SoC in reset, so the firmware is gone) or a
	 * system resume (which does not).  Ask the firmware; if it answers
	 * there is nothing to load, else start from scratch.
	 */
	if (again) {
		cancel_delayed_work_sync(&priv->stats_poll);
		if (mxl371x_mbox_cmd(phydev,
				     MXL_MOCA_CMD_GET_SOC_STATUS & 0xffff,
				     NULL, 0, rsp, ARRAY_SIZE(rsp),
				     MXL371X_MBOX_POLL_STATUS) >=
		    MXL_MOCA_SOC_STATUS_RSP_LEN)
			goto host_if;
		priv->fw_loaded = false;
		mxl371x_mbox_down(priv);
	}

	/*
	 * The config blobs first, whatever the SoC does below: a re-init needs
	 * them, and it is the re-init that retries a firmware that did not
	 * start.
	 */
	if (!priv->cfg_ready && mxl371x_load_blobs(phydev) < 0)
		dev_warn(dev, "MoCA config blobs not loaded; link will stay down\n");

	priv->joined = false;
	priv->soc_off = false;

	/*
	 * Load firmware.  The boot path can
	 * occasionally fail to start the CPU: try a second time right away,
	 * then leave it to the status poll, which retries through the re-init.
	 * A failure here is not fatal: the SGMII/HSGMII backhaul link can still
	 * come up without the MoCA management firmware, so log honestly and
	 * continue.  priv->fw_loaded reflects the real state.
	 */
	for (attempt = 0; attempt < 2; attempt++) {
		ret = mxl371x_load_firmware(phydev, again || attempt > 0);
		if ((ret == 0 && priv->mbox_ready) || priv->fw_missing)
			break;
		dev_warn(dev, "Firmware start attempt %d failed (%d)\n",
			 attempt + 1, ret);
		priv->fw_loaded = false;
		mxl371x_mbox_down(priv);
	}
	if (ret < 0)
		dev_warn(dev, "Firmware not confirmed running (%d); MoCA management unavailable, link may still work\n",
			 ret);

	/*
	 * Push the boot configuration (band plan, power maps, GUID) and admit
	 * the node to the MoCA network over the mailbox.  Without this the
	 * firmware boots unconfigured and the coax link stays down, which is
	 * what an interface that is not up gets: coax_work sends the
	 * configuration when it comes up.
	 */
	if (priv->fw_loaded && priv->mbox_ready && priv->started) {
		priv->cfg_stale = false;
		if (mxl371x_apply_config(phydev) < 0)
			dev_warn(dev, "MoCA boot config not applied; link may stay down\n");
		else
			priv->joined = true;

		mxl371x_read_moca_status(phydev);
	}

host_if:
	/* Configure SGMII/HSGMII interface
	 * Uses device tree phy-mode if set, otherwise detects from hardware */
	ret = mxl371x_config_sgmii(phydev);
	if (ret < 0)
		dev_err(dev, "SGMII configuration failed: %d\n", ret);

	/* Start statistics polling; with the interface down there is no link. */
	priv->brought_up = true;
	priv->bringup_done = true;
	if (priv->started)
		schedule_delayed_work(&priv->stats_poll, HZ);

	dev_info(dev, "MoCA PHY initialized (%s boot, MoCA v%u.%u, %uMbps)\n",
		 priv->warm_boot ? "warm" : "cold",
		 priv->moca_version >> 4, priv->moca_version & 0xf, phydev->speed);

	mutex_unlock(&priv->apply_lock);
}

static int mxl371x_config_init(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	struct device *dev = &phydev->mdio.dev;
	int ret;

	/* Get device information */
	ret = mxl371x_get_device_info(phydev);
	if (ret < 0)
		return ret;

	/* Warm or cold boot, for the log; the firmware is loaded either way. */
	priv->warm_boot = mxl371x_check_firmware_running(phydev);

	/*
	 * phylib calls config_init at every attach and on a system resume, not
	 * once: the sysfs group and the hwmon device are made the first time
	 * only.
	 */
	if (!priv->init_once) {
		/* Create sysfs attributes */
		ret = sysfs_create_group(&phydev->mdio.dev.kobj,
					 &mxl371x_attr_group);
		if (ret < 0) {
			dev_err(dev, "Failed to create sysfs attributes: %d\n",
				ret);
			return ret;
		}
		priv->init_once = true;

		/* Initialize hwmon temperature sensor */
		ret = mxl371x_hwmon_init(phydev);
		if (ret < 0)
			dev_warn(dev, "Failed to init hwmon: %d\n", ret);
	}

	/*
	 * The firmware upload and the rest of the bring-up go on in the
	 * background; the resume that follows must not start the poll before
	 * that is done.
	 */
	priv->bringup_done = false;
	schedule_work(&priv->fw_work);

	return 0;
}

static int mxl371x_probe(struct phy_device *phydev)
{
	struct mxl371x_priv *priv;

	priv = devm_kzalloc(&phydev->mdio.dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	phydev->priv = priv;
	priv->phydev = phydev;
	/* The PHY node's "label" names the hwmon sensor, when there is one. */
	if (device_property_read_string(&phydev->mdio.dev, "label",
					&priv->label))
		priv->label = NULL;
	mutex_init(&priv->mbox_lock);
	mutex_init(&priv->cfg_lock);
	mutex_init(&priv->apply_lock);
	mutex_init(&priv->cmd_lock);
	mutex_init(&priv->attr_lock);
	INIT_DELAYED_WORK(&priv->stats_poll, mxl371x_stats_poll_work);
	INIT_DELAYED_WORK(&priv->recover_work, mxl371x_recover_work);
	INIT_DELAYED_WORK(&priv->coax_work, mxl371x_coax_work);
	INIT_WORK(&priv->fw_work, mxl371x_fw_work);
	mutex_init(&priv->rates_lock);
	return 0;
}

static void mxl371x_remove(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;

	/*
	 * The attributes first: a moca_cfg_apply write runs a re-init, which
	 * starts the poll.  Then the work items, which start one another (the
	 * poll schedules the recovery, the recovery and the bring-up schedule
	 * the poll): a plain cancel of each in turn can leave one queued on
	 * memory that is about to be freed, so disable them, which also
	 * refuses any later queueing.
	 */
	if (priv->init_once)
		sysfs_remove_group(&phydev->mdio.dev.kobj, &mxl371x_attr_group);
	disable_delayed_work_sync(&priv->coax_work);
	disable_work_sync(&priv->fw_work);
	disable_delayed_work_sync(&priv->recover_work);
	disable_delayed_work_sync(&priv->stats_poll);
}

static int mxl371x_read_status(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;
	int ret;

	ret = genphy_read_status(phydev);
	if (ret < 0)
		return ret;

	/*
	 * The backhaul is a fixed-speed SGMII/HSGMII link with no copper
	 * autoneg, but genphy_read_status() derives speed/duplex from the
	 * standard registers (not implemented on this PHY) and clobbers the
	 * configured values back to ~1G.  Re-assert the fixed backhaul rate so
	 * phylink programs the switch SerDes correctly (e.g. 2.5G for HSGMII).
	 */
	if (priv->backhaul_speed) {
		phydev->speed = priv->backhaul_speed;
		phydev->duplex = DUPLEX_FULL;
	}

	/*
	 * Report the MoCA link from the value cached by the stats workqueue --
	 * do not issue mailbox commands here, as read_status runs under the phy
	 * lock and a mailbox round-trip can block for seconds on a wedged SoC.
	 */
	if (priv->fw_loaded)
		phydev->link = (priv->link_status == MOCA_LINK_UP);

	return 0;
}

static int mxl371x_config_aneg(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;

	/*
	 * phylib gets here once the interface is up, not when the PHY is only
	 * attached (resume is called for both).
	 */
	if (!priv->started) {
		priv->started = true;
		cancel_delayed_work(&priv->coax_work);
		schedule_delayed_work(&priv->coax_work, 0);
	}

	phydev->autoneg = AUTONEG_DISABLE;
	phydev->duplex = DUPLEX_FULL;
	return 0;
}

static int mxl371x_suspend(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;

	/*
	 * Disabled, not just cancelled: the poll and the recovery schedule one
	 * another, and a re-init from sysfs or the end of the bring-up would
	 * start the poll again while suspended.
	 */
	if (!priv->suspended) {
		disable_delayed_work_sync(&priv->recover_work);
		disable_delayed_work_sync(&priv->stats_poll);
		priv->suspended = true;
	}

	/*
	 * Not at once: a network restart takes the interface down and up again,
	 * and a rejoin costs seconds and disturbs the other nodes.
	 */
	if (priv->started) {
		priv->started = false;
		cancel_delayed_work(&priv->coax_work);
		schedule_delayed_work(&priv->coax_work, MXL_MOCA_LEAVE_DELAY);
	}
	return genphy_suspend(phydev);
}

static int mxl371x_resume(struct phy_device *phydev)
{
	struct mxl371x_priv *priv = phydev->priv;

	/*
	 * A PHY suspend/resume does NOT by itself reset the MoCA SoC, so
	 * fw_loaded must NOT be cleared here.  coax_work clears it when it takes
	 * the SoC off the coax, and loads the firmware again afterwards.
	 *
	 * phylib also resumes the PHY right after config_init, while fw_work
	 * is still bringing the SoC up: the poll must stay out of the mailbox
	 * until that is done, and fw_work starts it then.
	 */
	if (priv->suspended) {
		enable_delayed_work(&priv->recover_work);
		enable_delayed_work(&priv->stats_poll);
		priv->suspended = false;
	}
	if (priv->bringup_done && priv->joined)
		schedule_delayed_work(&priv->stats_poll, HZ);
	return genphy_resume(phydev);
}

static int mxl371x_get_features(struct phy_device *phydev)
{
	/* MoCA is a fixed-speed backplane-style interface; standard copper
	 * autoneg registers are not implemented.  Declare exactly what this
	 * chip supports so phylink validation passes.  The host-side serdes
	 * runs at 2500/1000baseX (HSGMII/SGMII), but the PHY's line side is
	 * coax, so report the medium as BNC -- the wire type is a property of
	 * the PHY, independent of how the host attaches to it. */
	linkmode_zero(phydev->supported);
	linkmode_set_bit(ETHTOOL_LINK_MODE_2500baseX_Full_BIT, phydev->supported);
	linkmode_set_bit(ETHTOOL_LINK_MODE_1000baseX_Full_BIT, phydev->supported);
	linkmode_set_bit(ETHTOOL_LINK_MODE_BNC_BIT, phydev->supported);
	linkmode_set_bit(ETHTOOL_LINK_MODE_Pause_BIT, phydev->supported);
	linkmode_set_bit(ETHTOOL_LINK_MODE_Asym_Pause_BIT, phydev->supported);
	phydev->port = PORT_BNC;
	return 0;
}

static int mxl371x_match_phy_device(struct phy_device *phydev,
				    const struct phy_driver *drv)
{
	return ((phydev->phy_id & MXL371X_OUI_MASK) == MXL371X_OUI);
}

/*
 * Per-peer coax PHY rates as named ethtool -S statistics (Mbps gauges).  This
 * is the standard-tools channel for the asymmetric, dynamic MoCA rates -- the
 * interface speed stays the fixed backhaul rate.
 */
static int mxl371x_get_sset_count(struct phy_device *phydev)
{
	return 2 * MXL_MOCA_MAX_NODES;
}

static void mxl371x_get_strings(struct phy_device *phydev, u8 *data)
{
	int n;

	for (n = 0; n < MXL_MOCA_MAX_NODES; n++)
		ethtool_sprintf(&data, "moca_tx_phy_rate_node%d", n);
	for (n = 0; n < MXL_MOCA_MAX_NODES; n++)
		ethtool_sprintf(&data, "moca_rx_phy_rate_node%d", n);
}

static void mxl371x_get_stats(struct phy_device *phydev,
			      struct ethtool_stats *stats, u64 *data)
{
	struct mxl371x_priv *priv = phydev->priv;
	int n, i = 0;

	for (n = 0; n < MXL_MOCA_MAX_NODES; n++)
		data[i++] = priv->phy_rate_tx[n];
	for (n = 0; n < MXL_MOCA_MAX_NODES; n++)
		data[i++] = priv->phy_rate_rx[n];
}

static struct phy_driver mxl371x_drivers[] = {
	{
		PHY_ID_MATCH_EXACT(MXL3710_PHY_ID),
		.name		= "MaxLinear MXL3710 MoCA 2.5",
		.probe		= mxl371x_probe,
		.remove		= mxl371x_remove,
		.get_features	= mxl371x_get_features,
		.config_init	= mxl371x_config_init,
		.config_aneg	= mxl371x_config_aneg,
		.read_status	= mxl371x_read_status,
		.get_phy_stats	= mxl371x_get_phy_stats,
		.get_sset_count	= mxl371x_get_sset_count,
		.get_strings	= mxl371x_get_strings,
		.get_stats	= mxl371x_get_stats,
		.suspend	= mxl371x_suspend,
		.resume		= mxl371x_resume,
		.read_page	= mxl371x_read_page,
		.write_page	= mxl371x_write_page,
		/* C22 regs 13/14 are the MXL mailbox window, not MMD
		 * access regs - block phylib's indirect MMD fallback. */
		.read_mmd	= genphy_read_mmd_unsupported,
		.write_mmd	= genphy_write_mmd_unsupported,
	}, {
		PHY_ID_MATCH_EXACT(MXL3711_PHY_ID),
		.name		= "MaxLinear MXL3711 MoCA 2.5",
		.probe		= mxl371x_probe,
		.remove		= mxl371x_remove,
		.get_features	= mxl371x_get_features,
		.config_init	= mxl371x_config_init,
		.config_aneg	= mxl371x_config_aneg,
		.read_status	= mxl371x_read_status,
		.get_phy_stats	= mxl371x_get_phy_stats,
		.get_sset_count	= mxl371x_get_sset_count,
		.get_strings	= mxl371x_get_strings,
		.get_stats	= mxl371x_get_stats,
		.suspend	= mxl371x_suspend,
		.resume		= mxl371x_resume,
		.read_page	= mxl371x_read_page,
		.write_page	= mxl371x_write_page,
		/* C22 regs 13/14 are the MXL mailbox window, not MMD
		 * access regs - block phylib's indirect MMD fallback. */
		.read_mmd	= genphy_read_mmd_unsupported,
		.write_mmd	= genphy_write_mmd_unsupported,
	}, {
		.match_phy_device = mxl371x_match_phy_device,
		.name		= "MaxLinear MXL371x MoCA 2.5",
		.probe		= mxl371x_probe,
		.remove		= mxl371x_remove,
		.get_features	= mxl371x_get_features,
		.config_init	= mxl371x_config_init,
		.config_aneg	= mxl371x_config_aneg,
		.read_status	= mxl371x_read_status,
		.get_phy_stats	= mxl371x_get_phy_stats,
		.get_sset_count	= mxl371x_get_sset_count,
		.get_strings	= mxl371x_get_strings,
		.get_stats	= mxl371x_get_stats,
		.suspend	= mxl371x_suspend,
		.resume		= mxl371x_resume,
		.read_page	= mxl371x_read_page,
		.write_page	= mxl371x_write_page,
		/* C22 regs 13/14 are the MXL mailbox window, not MMD
		 * access regs - block phylib's indirect MMD fallback. */
		.read_mmd	= genphy_read_mmd_unsupported,
		.write_mmd	= genphy_write_mmd_unsupported,
	},
};

module_phy_driver(mxl371x_drivers);

static const struct mdio_device_id __maybe_unused mxl371x_tbl[] = {
	{ PHY_ID_MATCH_VENDOR(MXL371X_OUI) },
	{ PHY_ID_MATCH_EXACT(MXL3710_PHY_ID) },
	{ PHY_ID_MATCH_EXACT(MXL3711_PHY_ID) },
	{ }
};

MODULE_DEVICE_TABLE(mdio, mxl371x_tbl);
MODULE_FIRMWARE(MXL371X_FW_LEUCADIA);
MODULE_FIRMWARE(MXL371X_FW_CARDIFF);
MODULE_DESCRIPTION("MaxLinear MXL371x MoCA 2.5 PHY driver");
MODULE_AUTHOR("Kenneth Kasilag");
MODULE_LICENSE("GPL");
