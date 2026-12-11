// A water/meth board's side of the CAN firmware transfer (can_contract/firmware_update.h's
// Receiver, as main_pcb.cpp uses it), on a PC: test_can_update.py drives tools/can_update.py
// against it. One frame in per line (8 bytes, hex), one line out: the reply or "-".
// The installed image is written to the file named on the command line.
#include <cstdio>
#include <cstring>
#include <vector>
#include <zlib.h>
#include <can_contract/firmware_update.h>

namespace fw = can_protocol::firmware;

struct Flash {
  std::vector<uint8_t> image;
  bool begin(uint32_t size) { image.clear(); return size <= 0x330000; }
  bool write(const uint8_t *data, uint32_t length) { image.insert(image.end(), data, data + length); return true; }
  bool finish() { return true; }
  void abort() { image.clear(); }
  bool confirm() { return true; }
};

struct ZlibInflate {   // The board unpacks with its ROM's decompressor; zlib stands in for it here
  static constexpr bool kAvailable = true;
  bool begin() { return true; }
  void end() {}
  bool unpack(const uint8_t *in, uint32_t inLength, uint8_t *out, uint32_t outLength) {
    uLongf got = outLength;
    return uncompress(out, &got, in, inLength) == Z_OK && got == outLength;
  }
};

int main(int argc, char **argv) {
  Flash flash;
  fw::Receiver<Flash, ZlibInflate> module(fw::TARGET_WATER_METH, 0x0000BEEF, flash);
  char line[64];
  uint32_t now = 0;
  while (fgets(line, sizeof(line), stdin)) {
    can_protocol::CanFrame in{}, reply{};
    in.id = fw::ID_COMMAND;
    in.dlc = 8;
    for (int i = 0; i < 8; ++i) {
      unsigned v = 0;
      sscanf(line + 2 * i, "%2x", &v);
      in.data[i] = static_cast<uint8_t>(v);
    }
    fw::Action action = fw::Action::NONE;
    now += 1;
    if (module.handle(in, reply, now, action)) {
      for (int i = 0; i < 8; ++i) printf("%02x", reply.data[i]);
      printf("\n");
    } else {
      printf("-\n");
    }
    if (action == fw::Action::RESTART && argc > 1) {
      FILE *out = fopen(argv[1], "wb");
      if (out) { fwrite(flash.image.data(), 1, flash.image.size(), out); fclose(out); }
    }
    fflush(stdout);
  }
  return 0;
}
