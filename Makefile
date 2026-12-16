PREFIX ?= /usr/local
BINDIR ?= $(PREFIX)/sbin
UNITDIR ?= /etc/systemd/system
DESTDIR ?=

LIBC ?= musl
TARGET := rpi-max-boost
SRC := rpi-max-boost.c
SERVICE := rpi-max-boost.service
REDUCTION_STEPS ?= 5
STATIC ?= 1

ifeq ($(LIBC),musl)
CC := musl-gcc
else ifeq ($(LIBC),glibc)
CC := cc
else
$(error LIBC must be musl or glibc)
endif

MACHINE := $(shell uname -m)
A76_FLAGS := -mcpu=cortex-a76 -mtune=cortex-a76

ifneq (,$(filter aarch64 arm64,$(MACHINE)))
NATIVE_FLAGS := $(A76_FLAGS)
else
NATIVE_FLAGS :=
endif

OPTFLAGS ?= -O3 -flto $(NATIVE_FLAGS)
WARNFLAGS := -Wall -Wextra -Wshadow -Wformat=2 -Wstrict-prototypes -Werror

CPPFLAGS += -DREDUCTION_STEPS=$(REDUCTION_STEPS)

CFLAGS += -std=c11 $(WARNFLAGS) $(OPTFLAGS) \
          -fno-plt -fno-semantic-interposition -fomit-frame-pointer \
          -ffunction-sections -fdata-sections

LDFLAGS += -flto -Wl,-O1,--gc-sections,--as-needed,-z,now,-z,relro -s

ifeq ($(STATIC),1)
LDFLAGS += -static
endif

.PHONY: all clean check install uninstall musl glibc

all: $(TARGET)

$(TARGET): $(SRC) Makefile
	$(CC) $(CPPFLAGS) $(CFLAGS) $(LDFLAGS) -o $@ $(SRC) $(LDLIBS)

check: $(TARGET)
	./$(TARGET) --help >/dev/null

install: $(TARGET)
	install -Dm0755 $(TARGET) $(DESTDIR)$(BINDIR)/$(TARGET)
	install -Dm0644 $(SERVICE) $(DESTDIR)$(UNITDIR)/$(SERVICE)

uninstall:
	rm -f $(DESTDIR)$(BINDIR)/$(TARGET)
	rm -f $(DESTDIR)$(UNITDIR)/$(SERVICE)

musl:
	$(MAKE) clean
	$(MAKE) LIBC=musl

glibc:
	$(MAKE) clean
	$(MAKE) LIBC=glibc

clean:
	rm -f $(TARGET)
