# SPDX-License-Identifier: MIT
PREFIX ?= /usr
BINDIR ?= $(PREFIX)/bin
SHAREDIR ?= $(PREFIX)/share/speakerguardd
UNITDIR ?= $(PREFIX)/lib/systemd/system
UDEVDIR ?= $(PREFIX)/lib/udev/rules.d
TARGET ?= aarch64-unknown-linux-musl
# The commit the binary names (`-V` and the journal): this checkout's, or
# what a package built from a tarball passes in.
SPEAKERGUARDD_COMMIT ?= $(shell git rev-parse --short=12 HEAD 2>/dev/null)
export SPEAKERGUARDD_COMMIT

all:
	cargo build --release --target $(TARGET)

test:
	cargo test

install: all install-k114
	install -dDm0755 $(DESTDIR)$(BINDIR) $(DESTDIR)$(SHAREDIR)/apple $(DESTDIR)$(UNITDIR) $(DESTDIR)$(UDEVDIR)
	install -pm0755 target/$(TARGET)/release/speakerguardd $(DESTDIR)$(BINDIR)/
	install -pm0644 conf/apple/*.conf $(DESTDIR)$(SHAREDIR)/apple/
	install -pm0644 speakerguardd.service $(DESTDIR)$(UNITDIR)/
	install -pm0644 95-speakerguardd.rules $(DESTDIR)$(UDEVDIR)/

install-k114:
	# The K114 (MacBook Pro 14-inch M5) variant: its own unit, udev rule, sense
	# helper and vendor profile. The unit's ExecStartPre selects the macaudio
	# "Speaker Volume Unlock" interface; without that write the driver refuses
	# the daemon's volume lock (EPERM) at every boot and the speakers stay at
	# the safe floor. See k114/speakerguardd-k114.service for the driver's own
	# comment on the selector.
	install -dDm0755 $(DESTDIR)$(PREFIX)/lib/speakerguardd-k114 \
		$(DESTDIR)$(SHAREDIR)-k114/apple \
		$(DESTDIR)$(UNITDIR) $(DESTDIR)$(UNITDIR)/speakersafetyd.service.d $(DESTDIR)$(UDEVDIR)
	install -pm0644 conf/apple/k114.conf $(DESTDIR)$(SHAREDIR)-k114/apple/
	install -pm0644 k114/speakerguardd-k114.service $(DESTDIR)$(UNITDIR)/
	install -pm0644 k114/50-k114-guard.conf $(DESTDIR)$(UNITDIR)/speakersafetyd.service.d/
	install -pm0644 k114/95-speakerguardd-k114.rules $(DESTDIR)$(UDEVDIR)/
	install -pm0755 k114/speakerguardd-k114-sense k114/use-feedback-guard \
		$(DESTDIR)$(PREFIX)/lib/speakerguardd-k114/

.PHONY: all test install install-k114
