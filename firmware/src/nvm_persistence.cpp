#include "nvm_persistence.h"

#include "platform_nvm.h"

namespace {

constexpr uint8_t kNibbleMask = 0x0FU;

uint8_t clamp_to_nibble(uint8_t value)
{
    return static_cast<uint8_t>(value & kNibbleMask);
}

}  // namespace

NvmPersistenceModule::NvmPersistenceModule() = default;

void NvmPersistenceModule::set_default_state(const NvmPersistentState &defaultState)
{
    defaultState_ = defaultState;
    if (!initialized_) {
        persistedState_ = defaultState_;
    }
}

bool NvmPersistenceModule::initialize(void)
{
    const bool loaded = load_active_page();
    initialized_ = true;
    return loaded;
}

void NvmPersistenceModule::register_provider(
    NvmField field,
    NvmProviderIsDirtyCallback isDirtyCallback,
    NvmProviderReadValueCallback readValueCallback,
    void *context)
{
    const uint8_t index = static_cast<uint8_t>(field);
    if (index >= 5U) {
        return;
    }

    providers_[index].isDirtyCallback = isDirtyCallback;
    providers_[index].readValueCallback = readValueCallback;
    providers_[index].context = context;
}

void NvmPersistenceModule::tick(uint32_t nowMilliseconds, bool safeToErase)
{
    if (!initialized_) {
        (void)initialize();
    }

    for (uint8_t i = 0U; i < 5U; ++i) {
        const Provider &provider = providers_[i];
        if ((provider.isDirtyCallback != nullptr) && provider.isDirtyCallback(provider.context)) {
            pendingChangedMask_ |= static_cast<uint8_t>(1U << i);
        }
    }

    if (pendingChangedMask_ == 0U) {
        return;
    }

    if (static_cast<uint32_t>(nowMilliseconds - lastFlushTimestampMilliseconds_) < flushIntervalMilliseconds) {
        return;
    }

    if (!ensure_page_ready(safeToErase)) {
        return;
    }

    NvmPersistentState snapshot = persistedState_;

    for (uint8_t i = 0U; i < 5U; ++i) {
        const Provider &provider = providers_[i];
        if ((provider.readValueCallback == nullptr) || ((pendingChangedMask_ & static_cast<uint8_t>(1U << i)) == 0U)) {
            continue;
        }

        const uint8_t value = provider.readValueCallback(provider.context);
        switch (static_cast<NvmField>(i)) {
        case NvmField::CurrentController:
            snapshot.current_controller = value;
            break;
        case NvmField::PendingController:
            snapshot.pending_controller = value;
            break;
        case NvmField::ProgrammedSpeed:
            snapshot.programmed_speed = value;
            break;
        case NvmField::ProgrammedBrake:
            snapshot.programmed_brake = value;
            break;
        case NvmField::ProgrammedFuel:
            snapshot.programmed_fuel = value;
            break;
        }
    }

    if (!append_record_pair(pendingChangedMask_, snapshot)) {
        if (rollover_to_inactive_page(safeToErase)) {
            (void)append_record_pair(pendingChangedMask_, snapshot);
        }
        return;
    }

    persistedState_ = snapshot;
    pendingChangedMask_ = 0U;
    lastFlushTimestampMilliseconds_ = nowMilliseconds;
}

const NvmPersistentState &NvmPersistenceModule::state(void) const
{
    return persistedState_;
}

uint16_t NvmPersistenceModule::active_page_erase_count(void) const
{
    return pageEraseCount_[activePageIndex_];
}

uint16_t NvmPersistenceModule::inactive_page_erase_count(void) const
{
    return pageEraseCount_[activePageIndex_ == 0U ? 1U : 0U];
}

bool NvmPersistenceModule::last_write_verify_failed(void) const
{
    return lastWriteVerifyFailed_;
}

uint16_t NvmPersistenceModule::detected_bad_cell_count(void) const
{
    return detectedBadCellCount_;
}

uint8_t NvmPersistenceModule::crc8(const uint8_t *data, uint8_t size)
{
    uint8_t crc = 0x00U;

    for (uint8_t i = 0U; i < size; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = static_cast<uint8_t>((crc << 1U) ^ 0x07U);
            } else {
                crc <<= 1U;
            }
        }
    }

    return crc;
}

uint8_t NvmPersistenceModule::field_mask_for(NvmField field)
{
    switch (field) {
    case NvmField::CurrentController:
        return fieldMaskCurrentController;
    case NvmField::PendingController:
        return fieldMaskPendingController;
    case NvmField::ProgrammedSpeed:
        return fieldMaskProgrammedSpeed;
    case NvmField::ProgrammedBrake:
        return fieldMaskProgrammedBrake;
    case NvmField::ProgrammedFuel:
        return fieldMaskProgrammedFuel;
    }

    return 0U;
}

uint64_t NvmPersistenceModule::pack_page_header(uint16_t epoch, uint16_t eraseCount, uint8_t pageTag)
{
    uint8_t bytes[8] = {};
    bytes[0] = pageHeaderMagic;
    bytes[1] = formatVersion;
    bytes[2] = static_cast<uint8_t>(epoch & 0xFFU);
    bytes[3] = static_cast<uint8_t>((epoch >> 8U) & 0xFFU);
    bytes[4] = static_cast<uint8_t>(eraseCount & 0xFFU);
    bytes[5] = static_cast<uint8_t>((eraseCount >> 8U) & 0xFFU);
    bytes[6] = pageTag;
    bytes[7] = crc8(bytes, 7U);

    uint64_t encoded = 0ULL;
    for (uint8_t i = 0U; i < 8U; ++i) {
        encoded |= static_cast<uint64_t>(bytes[i]) << (8U * i);
    }

    return encoded;
}

NvmPersistenceModule::PageHeader NvmPersistenceModule::unpack_page_header(uint64_t value, uint8_t expectedPageTag)
{
    PageHeader header = { false, 0U, 0U };
    uint8_t bytes[8] = {};

    for (uint8_t i = 0U; i < 8U; ++i) {
        bytes[i] = static_cast<uint8_t>((value >> (8U * i)) & 0xFFULL);
    }

    if ((bytes[0] != pageHeaderMagic) || (bytes[1] != formatVersion) || (bytes[6] != expectedPageTag)) {
        return header;
    }

    if (crc8(bytes, 7U) != bytes[7]) {
        return header;
    }

    header.valid = true;
    header.epoch = static_cast<uint16_t>(bytes[2] | (static_cast<uint16_t>(bytes[3]) << 8U));
    header.eraseCount = static_cast<uint16_t>(bytes[4] | (static_cast<uint16_t>(bytes[5]) << 8U));
    return header;
}

uint64_t NvmPersistenceModule::pack_data_record(
    const NvmPersistentState &state,
    uint8_t changedMask,
    uint8_t sequence)
{
    const uint8_t packedControllers = static_cast<uint8_t>(
        (clamp_to_nibble(state.pending_controller) << 4U) | clamp_to_nibble(state.current_controller));
    uint8_t bytes[8] = {};
    bytes[0] = dataRecordMagic;
    bytes[1] = changedMask;
    bytes[2] = sequence;
    bytes[3] = packedControllers;
    bytes[4] = clamp_to_nibble(state.programmed_speed);
    bytes[5] = clamp_to_nibble(state.programmed_brake);
    bytes[6] = clamp_to_nibble(state.programmed_fuel);
    bytes[7] = crc8(bytes, 7U);

    uint64_t encoded = 0ULL;
    for (uint8_t i = 0U; i < 8U; ++i) {
        encoded |= static_cast<uint64_t>(bytes[i]) << (8U * i);
    }

    return encoded;
}

NvmPersistenceModule::DataRecord NvmPersistenceModule::unpack_data_record(uint64_t value)
{
    DataRecord record = {};
    uint8_t bytes[8] = {};

    for (uint8_t i = 0U; i < 8U; ++i) {
        bytes[i] = static_cast<uint8_t>((value >> (8U * i)) & 0xFFULL);
    }

    if (bytes[0] != dataRecordMagic) {
        return record;
    }

    if (crc8(bytes, 7U) != bytes[7]) {
        return record;
    }

    record.valid = true;
    record.changedMask = bytes[1];
    record.sequence = bytes[2];
    record.state.current_controller = clamp_to_nibble(bytes[3]);
    record.state.pending_controller = clamp_to_nibble(static_cast<uint8_t>(bytes[3] >> 4U));
    record.state.programmed_speed = clamp_to_nibble(bytes[4]);
    record.state.programmed_brake = clamp_to_nibble(bytes[5]);
    record.state.programmed_fuel = clamp_to_nibble(bytes[6]);
    return record;
}

uint32_t NvmPersistenceModule::slot_address(uint32_t pageAddress, uint16_t slotIndex)
{
    return pageAddress + (static_cast<uint32_t>(slotIndex) * slotSizeBytes);
}

bool NvmPersistenceModule::is_erased_doubleword(uint64_t value)
{
    return value == 0xFFFFFFFFFFFFFFFFULL;
}

bool NvmPersistenceModule::load_active_page(void)
{
    PageHeader pageHeader0 = {};
    PageHeader pageHeader1 = {};
    NvmPersistentState state0 = defaultState_;
    NvmPersistentState state1 = defaultState_;
    uint8_t sequence0 = 0U;
    uint8_t sequence1 = 0U;
    uint16_t nextPair0 = 0U;
    uint16_t nextPair1 = 0U;

    const bool valid0 = read_latest_state_from_page(
        nvmPage0Address,
        0x50U,
        &pageHeader0,
        &state0,
        &sequence0,
        &nextPair0);
    const bool valid1 = read_latest_state_from_page(
        nvmPage1Address,
        0xA1U,
        &pageHeader1,
        &state1,
        &sequence1,
        &nextPair1);

    if (!valid0 && !valid1) {
        activePageIndex_ = 0U;
        activePageEpoch_ = 0U;
        persistedState_ = defaultState_;
        nextSequence_ = 0U;
        nextPairIndex_ = 0U;
        activePageFormatted_ = false;
        pageEraseCount_[0] = pageHeader0.eraseCount;
        pageEraseCount_[1] = pageHeader1.eraseCount;
        return false;
    }

    if (valid0 && (!valid1 || (pageHeader0.epoch >= pageHeader1.epoch))) {
        activePageIndex_ = 0U;
        activePageEpoch_ = pageHeader0.epoch;
        pageEraseCount_[0] = pageHeader0.eraseCount;
        pageEraseCount_[1] = pageHeader1.eraseCount;
        persistedState_ = state0;
        nextSequence_ = static_cast<uint8_t>(sequence0 + 1U);
        nextPairIndex_ = nextPair0;
    } else {
        activePageIndex_ = 1U;
        activePageEpoch_ = pageHeader1.epoch;
        pageEraseCount_[0] = pageHeader0.eraseCount;
        pageEraseCount_[1] = pageHeader1.eraseCount;
        persistedState_ = state1;
        nextSequence_ = static_cast<uint8_t>(sequence1 + 1U);
        nextPairIndex_ = nextPair1;
    }

    activePageFormatted_ = true;
    return true;
}

bool NvmPersistenceModule::read_latest_state_from_page(
    uint32_t pageAddress,
    uint8_t expectedPageTag,
    PageHeader *header,
    NvmPersistentState *state,
    uint8_t *sequence,
    uint16_t *nextPairIndex)
{
    if ((header == nullptr) || (state == nullptr) || (sequence == nullptr) || (nextPairIndex == nullptr)) {
        return false;
    }

    *header = unpack_page_header(platform_nvm_flash_read_doubleword(slot_address(pageAddress, 0U)), expectedPageTag);
    if (!header->valid) {
        return false;
    }

    bool hasAnyRecord = false;
    *state = defaultState_;
    *sequence = 0U;
    *nextPairIndex = 0U;

    for (uint16_t pairIndex = 0U; pairIndex < dataPairsPerPage; ++pairIndex) {
        const uint16_t primarySlot = static_cast<uint16_t>(firstDataSlotIndex + (pairIndex * 2U));
        const uint16_t mirrorSlot = static_cast<uint16_t>(primarySlot + 1U);

        const uint64_t rawPrimary = platform_nvm_flash_read_doubleword(slot_address(pageAddress, primarySlot));
        const uint64_t rawMirror = platform_nvm_flash_read_doubleword(slot_address(pageAddress, mirrorSlot));

        if (is_erased_doubleword(rawPrimary) && is_erased_doubleword(rawMirror)) {
            *nextPairIndex = pairIndex;
            return true;
        }

        const DataRecord primaryRecord = unpack_data_record(rawPrimary);
        const DataRecord mirrorRecord = unpack_data_record(rawMirror);

        if (!primaryRecord.valid && !mirrorRecord.valid) {
            continue;
        }

        DataRecord chosenRecord = {};
        if (primaryRecord.valid && mirrorRecord.valid) {
            chosenRecord = (primaryRecord.sequence >= mirrorRecord.sequence) ? primaryRecord : mirrorRecord;
        } else if (primaryRecord.valid) {
            chosenRecord = primaryRecord;
        } else {
            chosenRecord = mirrorRecord;
        }

        hasAnyRecord = true;
        *state = chosenRecord.state;
        *sequence = chosenRecord.sequence;
        *nextPairIndex = static_cast<uint16_t>(pairIndex + 1U);
    }

    return hasAnyRecord || header->valid;
}

bool NvmPersistenceModule::ensure_page_ready(bool safeToErase)
{
    if (activePageFormatted_) {
        return true;
    }

    if (!safeToErase) {
        return false;
    }

    if (!platform_nvm_flash_erase_page(active_page_address())) {
        return false;
    }

    pageEraseCount_[activePageIndex_] = static_cast<uint16_t>(pageEraseCount_[activePageIndex_] + 1U);

    const uint64_t header = pack_page_header(activePageEpoch_, pageEraseCount_[activePageIndex_], active_page_tag());
    if (!write_record_to_slot(slot_address(active_page_address(), 0U), header)) {
        return false;
    }

    nextPairIndex_ = 0U;
    nextSequence_ = 0U;
    activePageFormatted_ = true;
    return true;
}

bool NvmPersistenceModule::append_record_pair(uint8_t changedMask, const NvmPersistentState &state)
{
    if (nextPairIndex_ >= dataPairsPerPage) {
        return false;
    }

    const uint16_t primarySlot = static_cast<uint16_t>(firstDataSlotIndex + (nextPairIndex_ * 2U));
    const uint16_t mirrorSlot = static_cast<uint16_t>(primarySlot + 1U);

    const uint64_t primaryRecord = pack_data_record(state, changedMask, nextSequence_);
    const uint64_t mirrorRecord = pack_data_record(state, changedMask, nextSequence_);

    bool anyWriteSucceeded = false;

    if (write_record_to_slot(slot_address(active_page_address(), primarySlot), primaryRecord)) {
        anyWriteSucceeded = true;
    }

    if (write_record_to_slot(slot_address(active_page_address(), mirrorSlot), mirrorRecord)) {
        anyWriteSucceeded = true;
    }

    ++nextSequence_;
    ++nextPairIndex_;

    if (!anyWriteSucceeded) {
        return false;
    }

    if (detectedBadCellCount_ >= badCellRolloverThreshold) {
        nextPairIndex_ = dataPairsPerPage;
    }

    return true;
}

bool NvmPersistenceModule::write_record_to_slot(uint32_t slotAddress, uint64_t encodedRecord)
{
    lastWriteVerifyFailed_ = false;

    if (!platform_nvm_flash_program_doubleword(slotAddress, encodedRecord)) {
        lastWriteVerifyFailed_ = true;
        ++detectedBadCellCount_;
        return false;
    }

    const uint64_t readBack = platform_nvm_flash_read_doubleword(slotAddress);
    if (readBack != encodedRecord) {
        lastWriteVerifyFailed_ = true;
        ++detectedBadCellCount_;
        return false;
    }

    return true;
}

bool NvmPersistenceModule::rollover_to_inactive_page(bool safeToErase)
{
    if (!safeToErase) {
        return false;
    }

    const uint8_t oldActivePage = activePageIndex_;
    const uint8_t newActivePage = oldActivePage == 0U ? 1U : 0U;
    const uint32_t newPageAddress = (newActivePage == 0U) ? nvmPage0Address : nvmPage1Address;

    if (!platform_nvm_flash_erase_page(newPageAddress)) {
        return false;
    }

    pageEraseCount_[newActivePage] = static_cast<uint16_t>(pageEraseCount_[newActivePage] + 1U);
    const uint16_t newEpoch = static_cast<uint16_t>(activePageEpoch_ + 1U);

    const uint64_t header = pack_page_header(
        newEpoch,
        pageEraseCount_[newActivePage],
        (newActivePage == 0U) ? 0x50U : 0xA1U);
    if (!write_record_to_slot(slot_address(newPageAddress, 0U), header)) {
        return false;
    }

    activePageIndex_ = newActivePage;
    activePageEpoch_ = newEpoch;
    activePageFormatted_ = true;
    nextPairIndex_ = 0U;
    detectedBadCellCount_ = 0U;

    if (!append_record_pair(0x0FU, persistedState_)) {
        return false;
    }

    return true;
}

uint32_t NvmPersistenceModule::active_page_address(void) const
{
    return (activePageIndex_ == 0U) ? nvmPage0Address : nvmPage1Address;
}

uint32_t NvmPersistenceModule::inactive_page_address(void) const
{
    return (activePageIndex_ == 0U) ? nvmPage1Address : nvmPage0Address;
}

uint8_t NvmPersistenceModule::active_page_tag(void) const
{
    return (activePageIndex_ == 0U) ? 0x50U : 0xA1U;
}

uint8_t NvmPersistenceModule::inactive_page_tag(void) const
{
    return (activePageIndex_ == 0U) ? 0xA1U : 0x50U;
}
