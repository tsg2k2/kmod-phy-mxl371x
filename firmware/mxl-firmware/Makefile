# SPDX-License-Identifier: GPL-2.0-or-later

include $(TOPDIR)/rules.mk

PKG_NAME:=mxl-firmware
PKG_RELEASE:=1

PKG_SOURCE_PROTO:=git
PKG_SOURCE_URL:=https://github.com/tsg2k2/mxl371x-firmware.git
PKG_SOURCE_DATE:=2026-12-12
PKG_SOURCE_VERSION:=f841a365568bb963c211faadeb87051e42b163d5
PKG_MIRROR_HASH:=3ee9953a9239e5ba5486ef575edbebb0917b0dd699b5c7f8eb5e51f19ae65ba9

PKG_MAINTAINER:=Kenneth Kasilag <kenneth@kasilag.me>
PKG_LICENSE:=Proprietary

include $(INCLUDE_DIR)/package.mk

define Package/mxl-firmware
  SECTION:=firmware
  CATEGORY:=Firmware
  TITLE:=MaxLinear MXL371x MoCA PHY firmware (shared SoC ELF).
  URL:=$(PKG_SOURCE_URL)
endef

define Package/mxl-firmware/description
  Shared, board-independent SoC firmware ELF for the MaxLinear MXL371x MoCA 2.5
  PHY.  The per-board MoCA config blobs ship in a separate device package.
endef

# Per-device MoCA config blob package.  The driver loads these by plain name
# from /lib/firmware and packs them into the boot-config payloads at runtime;
# which board's blobs are installed is selected at build time by adding the
# matching mxl-firmware-<board> package to the device's DEVICE_PACKAGES.
define Package/mxl-firmware-verizon-cr1000a
  SECTION:=firmware
  CATEGORY:=Firmware
  TITLE:=MoCA config blobs for the Verizon CR1000A.
  DEPENDS:=+mxl-firmware
  URL:=$(PKG_SOURCE_URL)
endef

define Package/mxl-firmware-verizon-cr1000a/description
  Verizon CR1000A MoCA 2.5 config blobs (clink/mcast/rlapm/endet/sapm/rssi/
  platform), installed to /lib/firmware for the phy-mxl371x runtime packer.
endef

define Build/Compile
endef

define Package/mxl-firmware/install
	$(INSTALL_DIR) $(1)/lib/firmware
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/ccpu.elf.leucadia $(1)/lib/firmware/
endef

define Package/mxl-firmware-verizon-cr1000a/install
	$(INSTALL_DIR) $(1)/lib/firmware
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/verizon-cr1000a/*.bin $(1)/lib/firmware/
endef

$(eval $(call BuildPackage,mxl-firmware))
$(eval $(call BuildPackage,mxl-firmware-verizon-cr1000a))
