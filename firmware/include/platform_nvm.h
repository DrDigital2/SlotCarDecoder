#ifndef PLATFORM_NVM_H
#define PLATFORM_NVM_H

#include <stdbool.h>
#include <stdint.h>

uint64_t platform_nvm_flash_read_doubleword(uint32_t address);
bool platform_nvm_flash_program_doubleword(uint32_t address, uint64_t value);
bool platform_nvm_flash_erase_page(uint32_t pageStartAddress);

#endif
