CC ?= gcc
CXX ?= g++
CFLAGS := -Wall -Wextra -O2 -I../firmware/modules/opendroneid-core-c/libopendroneid
CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -O2 \
	-I../firmware/RemoteIDModule/src \
	-I../firmware/modules/opendroneid-core-c/libopendroneid

FW_SRCS := \
	../firmware/RemoteIDModule/src/mavlink/mavlink_framer.cpp \
	../firmware/RemoteIDModule/src/c2/c2_bridge.cpp \
	../firmware/RemoteIDModule/src/mqtt/mqtt_packet.cpp \
	../firmware/RemoteIDModule/src/modem/modem_rx_demux.cpp \
	../firmware/RemoteIDModule/src/modem/eg800k_gnss.cpp \
	../firmware/RemoteIDModule/src/modem/eg800k_modem.cpp \
	../firmware/RemoteIDModule/src/net/tdm_net_diag.cpp \
	../firmware/RemoteIDModule/src/rid/gnss_store.cpp \
	../firmware/RemoteIDModule/src/rid/rid_json_builder.cpp

ODID_C := ../firmware/modules/opendroneid-core-c/libopendroneid/opendroneid.c
ODID_O := build/opendroneid.o
BIN := build/test_firmware_core

.PHONY: test clean

test: $(BIN)
	./$(BIN)

$(ODID_O): $(ODID_C)
	@mkdir -p build
	$(CC) $(CFLAGS) -c $(ODID_C) -o $(ODID_O)

$(BIN): test_firmware_core.cpp $(FW_SRCS) $(ODID_O)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) test_firmware_core.cpp $(FW_SRCS) $(ODID_O) -o $(BIN)

clean:
	rm -rf build
