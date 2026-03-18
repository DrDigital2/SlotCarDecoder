#ifndef NVM_PERSISTENCE_H
#define NVM_PERSISTENCE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t current_controller;
    uint8_t pending_controller;
    uint8_t programmed_speed;
    uint8_t programmed_brake;
    uint8_t programmed_fuel;
} NvmPersistentState;

static constexpr uint8_t kNvmNoPendingController = 0x0FU;

enum class NvmField : uint8_t {
    CurrentController = 0,
    PendingController = 1,
    ProgrammedSpeed = 2,
    ProgrammedBrake = 3,
    ProgrammedFuel = 4,
};

typedef bool (*NvmProviderIsDirtyCallback)(void *context);
typedef uint8_t (*NvmProviderReadValueCallback)(void *context);

class NvmPersistenceModule final {
public:
    NvmPersistenceModule();

    void set_default_state(const NvmPersistentState &defaultState);
    bool initialize(void);

    void register_provider(
        NvmField field,
        NvmProviderIsDirtyCallback isDirtyCallback,
        NvmProviderReadValueCallback readValueCallback,
        void *context);

    void tick(uint32_t nowMilliseconds, bool safeToErase);

    const NvmPersistentState &state(void) const;

    uint16_t active_page_erase_count(void) const;
    uint16_t inactive_page_erase_count(void) const;
    bool last_write_verify_failed(void) const;
    uint16_t detected_bad_cell_count(void) const;

private:
    struct Provider {
        NvmProviderIsDirtyCallback isDirtyCallback;
        NvmProviderReadValueCallback readValueCallback;
        void *context;
    };

    struct PageHeader {
        bool valid;
        uint16_t epoch;
        uint16_t eraseCount;
    };

    struct DataRecord {
        bool valid;
        uint8_t changedMask;
        uint8_t sequence;
        NvmPersistentState state;
    };

    static constexpr uint32_t flashBaseAddress = 0x08000000UL;
    static constexpr uint32_t flashSizeBytes = 16UL * 1024UL;
    static constexpr uint32_t pageSizeBytes = 2UL * 1024UL;
    static constexpr uint32_t nvmPage0Address = flashBaseAddress + flashSizeBytes - (2UL * pageSizeBytes);
    static constexpr uint32_t nvmPage1Address = flashBaseAddress + flashSizeBytes - pageSizeBytes;

    static constexpr uint8_t pageHeaderMagic = 0xC3U;
    static constexpr uint8_t dataRecordMagic = 0xA5U;
    static constexpr uint8_t formatVersion = 0x03U;

    static constexpr uint8_t fieldMaskCurrentController = (1U << 0U);
    static constexpr uint8_t fieldMaskPendingController = (1U << 1U);
    static constexpr uint8_t fieldMaskProgrammedSpeed = (1U << 2U);
    static constexpr uint8_t fieldMaskProgrammedBrake = (1U << 3U);
    static constexpr uint8_t fieldMaskProgrammedFuel = (1U << 4U);

    static constexpr uint32_t slotSizeBytes = 8UL;
    static constexpr uint16_t slotsPerPage = static_cast<uint16_t>(pageSizeBytes / slotSizeBytes);
    static constexpr uint16_t firstDataSlotIndex = 1U;
    static constexpr uint16_t dataSlotsPerPage = slotsPerPage - firstDataSlotIndex;
    static constexpr uint16_t dataPairsPerPage = dataSlotsPerPage / 2U;

    static constexpr uint32_t flushIntervalMilliseconds = 100U;
    static constexpr uint8_t badCellRolloverThreshold = 4U;

    static uint8_t crc8(const uint8_t *data, uint8_t size);
    static uint8_t field_mask_for(NvmField field);

    static uint64_t pack_page_header(uint16_t epoch, uint16_t eraseCount, uint8_t pageTag);
    static PageHeader unpack_page_header(uint64_t value, uint8_t expectedPageTag);

    static uint64_t pack_data_record(const NvmPersistentState &state, uint8_t changedMask, uint8_t sequence);
    static DataRecord unpack_data_record(uint64_t value);

    static uint32_t slot_address(uint32_t pageAddress, uint16_t slotIndex);
    static bool is_erased_doubleword(uint64_t value);

    bool load_active_page(void);
    bool read_latest_state_from_page(
        uint32_t pageAddress,
        uint8_t expectedPageTag,
        PageHeader *header,
        NvmPersistentState *state,
        uint8_t *sequence,
        uint16_t *nextPairIndex);

    bool ensure_page_ready(bool safeToErase);
    bool append_record_pair(uint8_t changedMask, const NvmPersistentState &state);
    bool write_record_to_slot(uint32_t slotAddress, uint64_t encodedRecord);
    bool rollover_to_inactive_page(bool safeToErase);

    uint32_t active_page_address(void) const;
    uint32_t inactive_page_address(void) const;
    uint8_t active_page_tag(void) const;
    uint8_t inactive_page_tag(void) const;

    Provider providers_[5] = {};

    NvmPersistentState defaultState_ = {};
    NvmPersistentState persistedState_ = {};

    bool initialized_ = false;
    bool activePageFormatted_ = false;
    uint8_t activePageIndex_ = 0U;
    uint16_t activePageEpoch_ = 0U;
    uint16_t pageEraseCount_[2] = {0U, 0U};

    uint8_t nextSequence_ = 0U;
    uint16_t nextPairIndex_ = 0U;

    uint8_t pendingChangedMask_ = 0U;
    uint32_t lastFlushTimestampMilliseconds_ = 0U;

    bool lastWriteVerifyFailed_ = false;
    uint16_t detectedBadCellCount_ = 0U;
};

#endif
