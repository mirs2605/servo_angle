#pragma once
#include <cassert>
#include <cstdint>

struct FakeEeprom {
    uint8_t value = 255;
    uint8_t sweep[3] = {255, 255, 255};
    uint8_t read(int address) const {
        assert(address >= 0 && address <= 3);
        return address == 0 ? value : sweep[address - 1];
    }
    void update(int address, uint8_t data) {
        assert(address >= 0 && address <= 3);
        (address == 0 ? value : sweep[address - 1]) = data;
    }
};

inline FakeEeprom EEPROM;
