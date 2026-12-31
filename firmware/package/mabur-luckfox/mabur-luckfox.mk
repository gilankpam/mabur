################################################################################
#
# mabur-luckfox
#
################################################################################

# Prebuilt: this image's glibc toolchain cannot link Rockchip's uClibc
# libraries. firmware/builder.sh checks that the files are there.
MABUR_LUCKFOX_SITE = $(MABUR_SRC_DIR)/out/luckfox
MABUR_LUCKFOX_SITE_METHOD = local
MABUR_LUCKFOX_VERSION = local
MABUR_LUCKFOX_LICENSE = MIT

# mabur is not started at boot: the USB port is the only way in until usb-host
# gives it to the radio, so the init script is installed without its S number.
define MABUR_LUCKFOX_INSTALL_TARGET_CMDS
	$(INSTALL) -m 0755 -D $(@D)/maburd $(TARGET_DIR)/usr/bin/maburd
	$(INSTALL) -m 0755 -D $(@D)/maburcam $(TARGET_DIR)/usr/bin/maburcam
	$(INSTALL) -m 0755 -d $(TARGET_DIR)/oem/usr/lib $(TARGET_DIR)/usr/share/iqfiles
	$(INSTALL) -m 0755 -t $(TARGET_DIR)/oem/usr/lib $(@D)/lib/*
	mv $(TARGET_DIR)/oem/usr/lib/ld-uClibc.so.0 $(TARGET_DIR)/lib/ld-uClibc.so.0
	ln -sf ld-uClibc.so.0 $(TARGET_DIR)/lib/ld-uClibc.so.1
	$(INSTALL) -m 0644 -t $(TARGET_DIR)/usr/share/iqfiles $(@D)/iq/*
	$(INSTALL) -m 0755 -d $(TARGET_DIR)/usr/share/iqfiles-1080
	$(INSTALL) -m 0644 -t $(TARGET_DIR)/usr/share/iqfiles-1080 $(@D)/iq-1080/*
	$(INSTALL) -m 0644 -D $(@D)/hpmcu_wrap.bin $(TARGET_DIR)/lib/firmware/hpmcu_wrap.bin
	$(INSTALL) -m 0755 -D $(MABUR_SRC_DIR)/bundle/S96mabur $(TARGET_DIR)/etc/init.d/mabur
	$(INSTALL) -m 0644 -D $(MABUR_SRC_DIR)/bundle/mabur.luckfox.toml $(TARGET_DIR)/etc/mabur.toml
	$(SED) 's|^sensor_bin = "[^"]*"|sensor_bin = "/usr/share/iqfiles-1080"|' $(TARGET_DIR)/etc/mabur.toml
endef

$(eval $(generic-package))
