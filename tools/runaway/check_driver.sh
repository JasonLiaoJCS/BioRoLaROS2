#!/bin/bash
# Syntax and hardware-free unit tests on Orin. Never link a live NI library.
set -eu
cd "$(dirname "$0")"
: "${DRIVER:?path to patched rinbo_fpga_driver}" "${CURSES_TAR:?sb-curses.tar}"
x=$(mktemp -d)
cp "$DRIVER"/include/* "$x/"
# The legacy NI headers have no aarch64 target. Only the throwaway copy changes.
sed -i 's/#error Unsupported architecture./#define NiFpga_Linux 1/' "$x/NiFpga.h"
tar xf "$CURSES_TAR" -C "$x"
( cd "$DRIVER/../install/include"; protoc -I. --cpp_out="$x" --grpc_out="$x" --plugin=protoc-gen-grpc=/usr/bin/grpc_cpp_plugin *.proto )
flags=(-std=c++17 -pthread -I"$DRIVER/transport-recovery-20260914" -I"$x" -I../../install/include -I/usr/include/eigen3 -I"$DRIVER/../install/include/yaml-cpp" -I"$DRIVER/../install/include")
g++ "${flags[@]}" -fsyntax-only "$DRIVER"/src/{fpga_server,fpga_handler,console}.cpp
g++ "${flags[@]}" -ffunction-sections -fdata-sections -c "$DRIVER/src/fpga_handler.cpp" -o "$x/handler.o"
for test in io_test.cpp "$DRIVER"/main-leg-order.*/leg_registers.cpp; do
 g++ "${flags[@]}" -ffunction-sections -fdata-sections -Wl,--gc-sections "$test" "$x/handler.o" -o "$x/test"
 "$x/test"
done
