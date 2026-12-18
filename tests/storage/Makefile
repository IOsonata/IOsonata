ROOT := ../..
BUILD_DIR := build
CXX ?= c++
UNAME_S := $(shell uname -s)

ifeq ($(UNAME_S),Darwin)
HOST_INC := $(ROOT)/OSX/include
else
HOST_INC := $(ROOT)/Linux/include
endif

NVM_DISK_TEST := $(BUILD_DIR)/nvm_diskio_test
NVM_DISK_SOURCES := \
	$(ROOT)/exemples/storage/nvm_diskio_test.cpp \
	$(ROOT)/src/storage/diskio_nvm.cpp \
	$(ROOT)/src/storage/diskio_impl.cpp \
	$(ROOT)/src/storage/nvm.cpp \
	$(ROOT)/src/device.cpp \
	$(ROOT)/src/device_intrf.cpp

.PHONY: test-nvm-disk clean

test-nvm-disk: $(NVM_DISK_TEST)
	./$(NVM_DISK_TEST)

$(NVM_DISK_TEST): $(NVM_DISK_SOURCES)
	@mkdir -p $(BUILD_DIR)
	$(CXX) -std=gnu++2b -O1 -I$(ROOT)/include \
		-I$(ROOT)/include/storage -I$(HOST_INC) \
		-I$(ROOT)/tests/dfu/hostport \
		$(NVM_DISK_SOURCES) -o $@

clean:
	rm -rf $(BUILD_DIR)

C6_NVM_TEST := $(BUILD_DIR)/esp32c6_nvm_test
C6_NVM_SOURCES := ../esp32/nvm_test.cpp \
	$(ROOT)/RISCV/Espressif/src/nvm_esp32c6.cpp \
	$(filter-out $(ROOT)/exemples/storage/nvm_diskio_test.cpp,$(NVM_DISK_SOURCES))

.PHONY: test-esp32c6-nvm

test-esp32c6-nvm: $(C6_NVM_TEST)
	./$(C6_NVM_TEST)

$(C6_NVM_TEST): $(C6_NVM_SOURCES) ../esp32/nvm_flash_model.h
	@mkdir -p $(BUILD_DIR)
	$(CXX) -std=gnu++2b -O1 -DESP32C6 -I$(ROOT)/include \
		-I$(ROOT)/RISCV/Espressif/include -I$(ROOT)/tests/dfu/hostport \
		$(C6_NVM_SOURCES) -o $@

NVM_RECORD_TEST := $(BUILD_DIR)/nvm_record_test
NVM_RECORD_SOURCES := $(ROOT)/exemples/storage/nvm_record_test.cpp \
	$(ROOT)/src/storage/nvm_record.cpp \
	$(ROOT)/src/storage/nvm.cpp $(ROOT)/src/device.cpp $(ROOT)/src/device_intrf.cpp \
	$(ROOT)/src/syslog.cpp $(ROOT)/src/cfifo.c

.PHONY: test-nvm-record
test-nvm-record: $(NVM_RECORD_TEST)
	$(NVM_RECORD_TEST)

$(NVM_RECORD_TEST): $(NVM_RECORD_SOURCES) $(ROOT)/include/storage/nvm_record.h
	mkdir -p $(BUILD_DIR)
	$(CXX) -std=gnu++23 -O2 -I$(ROOT)/include -I$(ROOT)/include/storage \
		-I$(HOST_INC) -I$(ROOT)/tests/dfu/hostport $(NVM_RECORD_SOURCES) -o $@
