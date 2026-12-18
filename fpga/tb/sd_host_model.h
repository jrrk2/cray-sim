// A model of lowRISC's SD host (sd_periph, as on z86_pc's and legend64's VC707 boards) at its
// register port, with a card behind it whose contents are an image file: what fw/ios_fw.c's driver
// does (CMD0, 8, 55, ACMD41, 2, 3, 9, 7, ACMD6, single-block reads and writes through the buffer,
// no DMA).  A command finishes CMD_CLOCKS after start, its data DATA_CLOCKS after that.  Anything
// else the driver asks for stops the test: the model is only as good as what it knows.
//
// The port: req held until ack; ack (one clock after req) held until req falls.  addr is the
// doubleword index: bit 11 clear the registers (index addr[4:0]), set the 4 KiB buffer (addr[8:0]).
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

class SdHostModel {
public:
    static const int CMD_CLOCKS = 200, DATA_CLOCKS = 2000;
    explicit SdHostModel(const std::string &image) {
        if (image.empty()) return;
        int fd = open(image.c_str(), O_RDONLY);
        if (fd < 0) { std::perror(image.c_str()); std::exit(2); }
        struct stat st; fstat(fd, &st);
        size_ = st.st_size;
        // private: the card's writes stay in this run
        mem_ = (uint8_t *)mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd, 0);
        close(fd);
        if (mem_ == MAP_FAILED) { std::perror("mmap"); std::exit(2); }
        blocks_ = size_ / 512;
    }
    // one clock: the port's inputs now, its outputs for the next clock
    void clock(bool req, bool we, uint32_t addr, uint8_t be, uint64_t wdata, bool &ack, uint64_t &rdata) {
        if (busy_ > 0 && --busy_ == 0) finish();
        if (!req) { ack_ = false; }
        else if (!ack_) {
            ack_ = true;
            if (addr & 0x800) {
                uint32_t d = addr & 0x1ff;
                uint64_t v = 0;
                std::memcpy(&v, &buf_[8 * d], 8);
                if (we) {
                    for (int i = 0; i < 8; i++) if (be >> i & 1) buf_[8 * d + i] = (uint8_t)(wdata >> (8 * i));
                } else rdata_ = v;
            } else {
                uint32_t r = addr & 31;
                if (we) {
                    uint32_t v = (be & 0x0f) ? (uint32_t)wdata : (uint32_t)(wdata >> 32);
                    wr_[r] = v;
                    if (r == 5) start(v);
                } else rdata_ = read_reg(r);
            }
        }
        ack = ack_; rdata = rdata_;
    }
    uint64_t reads = 0, writes = 0, cmds = 0;
private:
    enum { ST_DATA_CRC_OK = 1 << 5, ST_CRC_OK = 1 << 6, ST_CMD_END = 1 << 8, ST_DATA_END = 1 << 10 };
    uint8_t *mem_ = nullptr;
    size_t size_ = 0, blocks_ = 0;
    uint8_t buf_[4096] = {};
    uint32_t wr_[32] = {}, resp_[4] = {}, status_ = 0, wait_ = 0, data_wait_ = 0;
    bool ack_ = false, acmd_ = false, selected_ = false;
    uint64_t rdata_ = 0;
    int busy_ = 0;
    uint32_t rca_ = 0x4567;
    bool data_ = false;

    [[noreturn]] void fail(const char *what, uint32_t a, uint32_t b) {
        std::fprintf(stderr, "\nSD model: %s (%u, 0x%x)\n", what, a, b);
        std::exit(3);
    }
    uint32_t read_reg(uint32_t r) {
        switch (r) {
            case 0: case 1: case 2: case 3: return resp_[r];
            case 4: return wait_;
            case 5: return status_;
            case 8: return data_wait_;
            case 12: return mem_ ? 0 : 1;
            default: return r >= 16 && r < 28 ? wr_[r - 16] : 0;
        }
    }
    void start(uint32_t v) {
        if (!(v & 1)) { status_ = 0; busy_ = 0; return; }
        if (busy_) fail("start while a command runs", wr_[3], 0);
        if (wr_[10] & 1) fail("DMA is not modelled", wr_[10], 0);
        busy_ = CMD_CLOCKS;
        data_ = false;
        uint32_t cmd = wr_[3], arg = wr_[2], how = wr_[4];
        ++cmds;
        std::memset(resp_, 0, sizeof resp_);
        wait_ = 0; data_wait_ = 0;
        if (!mem_) { wait_ = 0xffffffff; acmd_ = false; return; }      // no card: no answer
        bool acmd = acmd_;
        acmd_ = false;
        if (acmd) switch (cmd) {
            case 41: resp_[0] = 0xc0ff8000; return;                       // ready, high capacity
            case 6: if (arg != 2) fail("ACMD6 other than four lines", arg, 0); return;
            default: fail("ACMD not modelled", cmd, arg);
        }
        switch (cmd) {
            case 0: rca_ = 0x4567; selected_ = false; return;
            case 8: resp_[0] = arg & 0xfff; return;
            case 55: resp_[0] = 0x120; acmd_ = true; return;
            case 2: resp_[3] = 0x00035344; return;                         // CID: enough to be one
            case 3: resp_[0] = rca_ << 16; return;
            case 9: {                                                      // CSD version 2, C_SIZE from the image
                uint32_t csize = (uint32_t)(blocks_ / 1024) - 1;
                uint32_t csd[4] = {0x400e0032u, 0x5b590000u | (csize >> 16), (csize & 0xffff) << 16 | 0x7f80, 0x0a400000u};
                // the host's long response is the CSD shifted right by 8 (sd_long in the driver)
                resp_[3] = csd[0] >> 8;
                resp_[2] = csd[0] << 24 | csd[1] >> 8;
                resp_[1] = csd[1] << 24 | csd[2] >> 8;
                resp_[0] = csd[2] << 24 | csd[3] >> 8;
                return;
            }
            case 7: if ((arg >> 16) != rca_) fail("CMD7 with another RCA", arg, rca_); selected_ = true; resp_[0] = 0x700; return;
            case 17: case 24: {
                if (!selected_) fail("data command to an unselected card", cmd, arg);
                if ((how & 0x3c) != (cmd == 17 ? 0x34u : 0x2cu) || wr_[7] != 1 || wr_[8] != 512)
                    fail("data command set up other than for one 4-line block", how, wr_[7]);
                if (arg >= blocks_) fail("block past the end of the card", arg, (uint32_t)blocks_);
                if (cmd == 17) { std::memcpy(buf_, mem_ + 512ull * arg, 512); ++reads; }
                else { std::memcpy(mem_ + 512ull * arg, buf_, 512); ++writes; }
                resp_[0] = 0x900;
                data_ = true;
                busy_ = CMD_CLOCKS + DATA_CLOCKS;
                return;
            }
            default: fail("command not modelled", cmd, arg);
        }
    }
    void finish() { status_ = ST_CMD_END | ST_CRC_OK | (data_ ? ST_DATA_END | ST_DATA_CRC_OK : 0); }
};
