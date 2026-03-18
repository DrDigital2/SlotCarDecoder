#include "platform_nvm.h"

#include <stdbool.h>
#include <stdint.h>

class PlatformNvmStm32c0 final {
public:
    static uint64_t read_doubleword(uint32_t address)
    {
        return *reinterpret_cast<volatile const uint64_t *>(address);
    }

    static bool program_doubleword(uint32_t address, uint64_t value)
    {
        if (!wait_not_busy()) {
            return false;
        }

        unlock_flash();
        clear_status_errors();

        register32(flashBaseAddress, flashControlRegisterOffset) |= flashControlProgramBit;

        volatile uint32_t *target = reinterpret_cast<volatile uint32_t *>(address);
        target[0] = static_cast<uint32_t>(value & 0xFFFFFFFFULL);
        target[1] = static_cast<uint32_t>((value >> 32U) & 0xFFFFFFFFULL);

        const bool ok = wait_not_busy() && !has_status_errors();

        register32(flashBaseAddress, flashControlRegisterOffset) &= ~flashControlProgramBit;
        lock_flash();
        return ok;
    }

    static bool erase_page(uint32_t pageStartAddress)
    {
        if ((pageStartAddress < flashStartAddress) || (pageStartAddress >= flashEndAddress)) {
            return false;
        }

        const uint32_t pageIndex = (pageStartAddress - flashStartAddress) / flashPageSizeBytes;
        if (pageIndex > maxPageIndex) {
            return false;
        }

        if (!wait_not_busy()) {
            return false;
        }

        unlock_flash();
        clear_status_errors();

        volatile uint32_t &control = register32(flashBaseAddress, flashControlRegisterOffset);
        control &= ~(flashControlPnbMask | flashControlProgramBit | flashControlMassEraseBit);
        control |= flashControlPageEraseBit;
        control |= (pageIndex << flashControlPnbShift);
        control |= flashControlStartBit;

        const bool ok = wait_not_busy() && !has_status_errors();

        control &= ~(flashControlPageEraseBit | flashControlPnbMask);
        lock_flash();
        return ok;
    }

private:
    static constexpr uint32_t flashBaseAddress = 0x40022000UL;
    static constexpr uint32_t flashStartAddress = 0x08000000UL;
    static constexpr uint32_t flashEndAddress = flashStartAddress + (16UL * 1024UL);
    static constexpr uint32_t flashPageSizeBytes = 2UL * 1024UL;
    static constexpr uint32_t maxPageIndex = 7UL;

    static constexpr uint32_t flashKeyRegisterOffset = 0x08UL;
    static constexpr uint32_t flashStatusRegisterOffset = 0x10UL;
    static constexpr uint32_t flashControlRegisterOffset = 0x14UL;

    static constexpr uint32_t flashKey1 = 0x45670123UL;
    static constexpr uint32_t flashKey2 = 0xCDEF89ABUL;

    static constexpr uint32_t flashStatusBusy1Bit = (1UL << 16U);

    static constexpr uint32_t flashStatusErrorMask =
        (1UL << 1U)
        | (1UL << 3U)
        | (1UL << 4U)
        | (1UL << 5U)
        | (1UL << 6U)
        | (1UL << 7U)
        | (1UL << 8U)
        | (1UL << 9U)
        | (1UL << 10U)
        | (1UL << 11U)
        | (1UL << 14U)
        | (1UL << 15U);

    static constexpr uint32_t flashControlProgramBit = (1UL << 0U);
    static constexpr uint32_t flashControlPageEraseBit = (1UL << 1U);
    static constexpr uint32_t flashControlMassEraseBit = (1UL << 2U);
    static constexpr uint32_t flashControlPnbShift = 3U;
    static constexpr uint32_t flashControlPnbMask = (0x0FUL << flashControlPnbShift);
    static constexpr uint32_t flashControlStartBit = (1UL << 16U);
    static constexpr uint32_t flashControlLockBit = (1UL << 31U);

    static volatile uint32_t &register32(uint32_t baseAddress, uint32_t offset)
    {
        return *reinterpret_cast<volatile uint32_t *>(baseAddress + offset);
    }

    static bool wait_not_busy(void)
    {
        uint32_t timeout = 200000UL;
        while ((register32(flashBaseAddress, flashStatusRegisterOffset) & flashStatusBusy1Bit) != 0U) {
            if (timeout == 0U) {
                return false;
            }
            --timeout;
        }
        return true;
    }

    static bool has_status_errors(void)
    {
        return (register32(flashBaseAddress, flashStatusRegisterOffset) & flashStatusErrorMask) != 0U;
    }

    static void clear_status_errors(void)
    {
        register32(flashBaseAddress, flashStatusRegisterOffset) = flashStatusErrorMask;
    }

    static void unlock_flash(void)
    {
        if ((register32(flashBaseAddress, flashControlRegisterOffset) & flashControlLockBit) == 0U) {
            return;
        }

        register32(flashBaseAddress, flashKeyRegisterOffset) = flashKey1;
        register32(flashBaseAddress, flashKeyRegisterOffset) = flashKey2;
    }

    static void lock_flash(void)
    {
        register32(flashBaseAddress, flashControlRegisterOffset) |= flashControlLockBit;
    }
};

uint64_t platform_nvm_flash_read_doubleword(uint32_t address)
{
    return PlatformNvmStm32c0::read_doubleword(address);
}

bool platform_nvm_flash_program_doubleword(uint32_t address, uint64_t value)
{
    return PlatformNvmStm32c0::program_doubleword(address, value);
}

bool platform_nvm_flash_erase_page(uint32_t pageStartAddress)
{
    return PlatformNvmStm32c0::erase_page(pageStartAddress);
}
