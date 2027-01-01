################################################################################
#
# mabur
#
################################################################################

# Built from the mabur tree this package sits in (firmware/builder.sh exports
# MABUR_SRC_DIR), so an image is always the maburd of the commit it was built
# from. Buildroot rsyncs that tree into its build dir: the exclusions keep out
# the OpenIPC tree this build itself runs in, U-Boot, local build outputs, the
# docs, the unused third_party/devourer submodule (devourer is its own
# package), machine-local agent state and link keys.
ifeq ($(MABUR_SRC_DIR),)
$(error mabur: MABUR_SRC_DIR is not set (build through firmware/builder.sh))
endif
MABUR_SITE = $(MABUR_SRC_DIR)
MABUR_SITE_METHOD = local
MABUR_VERSION = local
MABUR_OVERRIDE_SRCDIR_RSYNC_EXCLUSIONS = \
	--exclude /firmware/openipc --exclude /firmware/u-boot-sigmastar \
	--exclude '/build*' --exclude /out --exclude /toolchain --exclude /logs \
	--exclude /docs --exclude /third_party/devourer \
	--exclude /.claude --exclude /.superpowers --exclude '/*.key'
MABUR_LICENSE = MIT
MABUR_SUPPORTS_IN_SOURCE_BUILD = NO

# devourer comes from its own package, NOT from mabur's git submodule
# (MABUR_GIT_SUBMODULES is deliberately unset). The submodule records a fixed
# SHA that lags the fork's master, and the in-tree cross-build
# (tools/build-arm.sh) does not use the submodule either -- it points
# DEVOURER_DIR at a sibling checkout. Sourcing devourer separately keeps the
# buildroot build consistent with that and lets both trees float.
MABUR_DEPENDENCIES = host-pkgconf devourer

# maburd links its own patched libusb statically, built by the script the bench
# build uses. It sits in a directory of its own inside the staging tree:
# pkg-config adds the sysroot in front of any path outside it. The image still
# ships Buildroot's libusb (Config.in): a maburd of v0.4.1 or older, put back
# by a rollback, loads it.
MABUR_LIBUSB = $(STAGING_DIR)/usr/mabur-libusb
define MABUR_BUILD_LIBUSB
	PATH=$(BR_PATH) $(@D)/tools/build-libusb-static.sh \
		"$(TARGET_CC)" $(GNU_TARGET_NAME) $(MABUR_LIBUSB)
endef
MABUR_PRE_CONFIGURE_HOOKS += MABUR_BUILD_LIBUSB
MABUR_CONF_ENV = PKG_CONFIG_LIBDIR=$(MABUR_LIBUSB)/lib/pkgconfig
# devourer includes <libusb-1.0/libusb.h>, one level above what the .pc names.
MABUR_MAKE_ENV = CPATH=$(MABUR_LIBUSB)/include

# The patch is only in our copy: refuse an image whose maburd loads another.
define MABUR_CHECK_LIBUSB
	! $(TARGET_READELF) -d $(MABUR_BUILDDIR)/drone/maburd | grep -q 'NEEDED.*libusb'
endef
MABUR_POST_BUILD_HOOKS += MABUR_CHECK_LIBUSB

# BUILD_SHARED_LIBS=OFF: devourer's add_library(devourer ...) has no explicit
# STATIC/SHARED, so it follows BUILD_SHARED_LIBS. Buildroot defaults that ON,
# which built libdevourer.so -- but the recipe installs only maburd, so on target
# maburd died with "error while loading shared libraries: libdevourer.so".
# Forcing it OFF links devourer (and mabur_common) statically into maburd, the
# same self-contained layout tools/build-arm.sh produces; the only remaining
# runtime deps are Buildroot's own libstdc++/libc, which are on the image.
# (maburd also dlopens the SigmaStar MI libraries from the vendor rootfs at
# runtime -- that is why it must stay a glibc DYNAMIC executable.)
#
# DEVOURER_LOG_MAX_LEVEL=WARN: compile out info/debug/trace. devourer logs one
# info line per TX frame ("bulk_send EP 5 OK N bytes"); at maburd's frame rate
# that floods RAM-backed /tmp/mabur.log until the next respawn truncates it.
#
# The DEVOURER_* chip selects mirror tools/build-arm.sh. Without them every
# Realtek family is compiled in -- including DEVOURER_8733B, which defaults ON
# upstream and must be OFF here. Keep the two lists in step. The one
# deliberate difference: the Jaguar3 die is the board's Kconfig radio choice
# (Config.in), where build-arm.sh is always the 8822E -- the bench drone's
# card. Exactly one of the two is ON, and maburd relies on that: it picks
# devourer's wide-TX IGI floor start from the die compiled in (0x22 on an
# 8822E-only build, 0x26 otherwise). With both ON an 8812EU would start at
# the CU's floor and lose uplink sensitivity at range.
#
# MABUR_BUILD_LINKBENCH=OFF: this is the drone image. The bench
# harnesses are neither installed nor useful on the SSC338Q.
MABUR_CONF_OPTS = \
	-DDEVOURER_DIR=$(DEVOURER_DIR) \
	-DMABUR_BOARD=$(or $(MABUR_BOARD),local) \
	-DMABUR_RELEASE=$(or $(MABUR_RELEASE),local) \
	-DMABUR_BUILD_TESTS=OFF \
	-DMABUR_BUILD_DRONE=ON \
	-DMABUR_BUILD_LINKBENCH=OFF \
	-DBUILD_SHARED_LIBS=OFF \
	-DDEVOURER_LOG_MAX_LEVEL=WARN \
	-DDEVOURER_JAGUAR1=OFF \
	-DDEVOURER_8814=OFF \
	-DDEVOURER_JAGUAR2_8822B=OFF \
	-DDEVOURER_JAGUAR2_8821C=OFF \
	-DDEVOURER_8733B=OFF \
	-DDEVOURER_KESTREL_8852B=OFF \
	-DDEVOURER_KESTREL_8852C=OFF

ifeq ($(BR2_PACKAGE_MABUR_RADIO_8812CU),y)
MABUR_CONF_OPTS += -DDEVOURER_JAGUAR3_8822C=ON -DDEVOURER_JAGUAR3_8822E=OFF
else
MABUR_CONF_OPTS += -DDEVOURER_JAGUAR3_8822C=OFF -DDEVOURER_JAGUAR3_8822E=ON
endif

# Config, init script and binary all come from the same floating master
# checkout, which is the whole point: an unknown key fails boot and the wrapper
# then respawns maburd forever at 2 s, so the three must never be mixed across
# commits. The json/toml either-or that used to live here is gone -- the TOML
# cutover landed on master and bundle/mabur.default.json no longer exists.
#
# Since 2026-09-08 that bundle file is not a neutral seed but a verbatim copy
# of the drone's own /etc/mabur.toml, so a fresh flash boots the flight
# configuration rather than something nobody has flown. Retune it in the mabur
# repo (tests/test_config.cpp pins it), not only on the device.
define MABUR_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(MABUR_BUILDDIR)/drone/maburd $(TARGET_DIR)/usr/bin/maburd
	# Installed as S00mabur, not S96mabur: busybox rcS runs /etc/init.d/S*
	# strictly serially in lexical order, and maburd goes FIRST -- ahead of
	# seedrng, syslogd, fake-hwclock, sysctl, customizer, mdev, network, ntpd,
	# dropbear and crond, none of which video needs (devtmpfs makes the
	# device nodes; mdev only adds SD-card automount rules). The MI modules
	# are no longer loaded by an init script at all: maburd runs
	# load_sigmastar itself (a constant in drone/src/maburd/real_mode.cpp) under its USB port reset,
	# so the insmod chain lands under the radio bring-up instead of ahead of
	# maburd's exec. Measured 2026-09-09: first AU on the GS 5.40 -> 4.37 s
	# of uptime (mabur docs/boot-time-findings-2026-09-07.md, "rcS, stamped").
	$(INSTALL) -D -m 0755 $(@D)/bundle/S96mabur $(TARGET_DIR)/etc/init.d/S00mabur
	$(INSTALL) -D -m 0644 $(@D)/bundle/mabur.default.toml $(TARGET_DIR)/etc/mabur.toml
endef

$(eval $(cmake-package))
