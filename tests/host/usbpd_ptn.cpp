/**
 * @file usbpd_ptn.cpp
 * @brief Exercise PTN5110's SDK-to-C++ VDM adapter with serviceable SDK callbacks.
 *
 * The fake SDK supplies packet completions and connector state. No I2C or mux hardware is used.
 */
#include "usbpd/ptn5110.hpp"
#include "usb_pd_interface.h"

#include <cassert>
#include <cstdio>

namespace
{
pd_instance_t native{}; ///< Simulated link status reported by the SDK.
pd_stack_callback_t callback = nullptr; ///< Event callback installed by Ptn5110::start.
void* context = nullptr; ///< Ptn5110 instance bound to the callback.
pd_svdm_command_param_t staged{}; ///< Native VDM parameters recorded by PD_Command.
unsigned commands = 0; ///< Number of commands submitted to the fake SDK.
uint32_t timeMs = 0; ///< Simulated wrapping clock.

class Video final : public DisplayPortHardware
{
  public:
    /** @copydoc DisplayPortHardware::pinAssignments */
    uint8_t pinAssignments(DisplayPortRole role) const override
    {
        return role == DisplayPortRole::Source ? uint8_t(DisplayPortPins::D) : 0;
    }

    /** @copydoc DisplayPortHardware::configure */
    bool configure(DisplayPortRole role, DisplayPortPins pins, bool flipped) override
    {
        assert(role == DisplayPortRole::Source && pins == DisplayPortPins::D && flipped);
        return routed = true;
    }

    /** @copydoc DisplayPortHardware::disable */
    void disable() override { routed = false; }
    /** @copydoc DisplayPortHardware::sinkHpd */
    bool sinkHpd() const override { return false; }
    /** @copydoc DisplayPortHardware::sourceHpd */
    void sourceHpd(bool asserted, bool irq) override { hpd = asserted; (void)irq; }

    bool routed = false; ///< Indicates a configured source lane path.
    bool hpd = false; ///< Mux's forwarded HPD level.
};

/**
 * @brief Poll the adapter and provide an SDK ACK for the expected outgoing VDM.
 * @param port Controller whose policy must submit the command.
 * @param command Expected Structured VDM command number.
 * @param words Optional SDK response objects.
 * @param count Number of response objects.
 */
void ack(usbpd::Ptn5110& port, uint8_t command, uint32_t* words = nullptr, uint8_t count = 0)
{
    const auto previous = commands;
    port.poll();
    assert(commands == previous + 1 && staged.vdmHeader.bitFields.command == command);
    pd_svdm_command_result_t result{};
    result.vdmHeader = staged.vdmHeader;
    result.vdoSop = staged.vdmSop;
    result.vdmCommand = command;
    result.vdoCount = count;
    result.vdoData = words;
    const auto previousPhase = port.getDisplayPortState();
    auto stale = result;
    stale.vdmHeader.bitFields.SVID ^= 1U;
    callback(context, PD_DPM_STRUCTURED_VDM_SUCCESS, &stale);
    assert(port.getDisplayPortState() == previousPhase);
    callback(context, PD_DPM_STRUCTURED_VDM_SUCCESS, &result);
}
}

extern "C"
{
/** @copydoc PD_InstanceInit */
pd_status_t PD_InstanceInit(pd_handle* handle, pd_stack_callback_t fn,
                            pd_power_handle_callback_t*, void* arg, pd_instance_config_t* config)
{
    assert(config->phyType == kPD_PhyPTN5110);
    *handle = &native;
    callback = fn;
    context = arg;
    return kStatus_PD_Success;
}
pd_status_t PD_InstanceDeinit(pd_handle) { return kStatus_PD_Success; }
void PD_InstanceTask(pd_handle) {}
void PD_PortArduino_TaskTick() {}
pd_status_t PD_Control(pd_handle, uint32_t, void*) { return kStatus_PD_Success; }

/** @copydoc PD_Command */
pd_status_t PD_Command(pd_handle, uint32_t command, void* data)
{
    ++commands;
    if (command != PD_DPM_CONTROL_HARD_RESET)
        staged = *static_cast<const pd_svdm_command_param_t*>(data);
    return kStatus_PD_Success;
}
}

/** @return Zero after verifying DP, conflict and timeout handling through NXP callbacks. */
int main()
{
    pd_phy_config_t phy{};
    Video video;
    usbpd::Ptn5110 port{phy, {[] { return timeMs; }, [](bool) { return true; }, 1000, true}, &video};
    assert(port.start({usbpd::Chip::Ptn5110, 0x50, 4}));
    native.isConnected = native.psmExplicitContractExisted = 1;
    native.ccUsed = kPD_CC2;
    native.psmCurState = PSM_PE_SRC_READY;
    native.curPowerRole = kPD_PowerRoleSource;
    native.curDataRole = kPD_DataRoleDFP;
    assert(port.requestAlternateMode(AlternateMode::DisplayPort).status == AlternateModeStatus::Accepted);
    assert(port.requestAlternateMode(AlternateMode::Thunderbolt3).status == AlternateModeStatus::Conflict);

    uint32_t identity[]{1u << 26, 0, 0};
    uint32_t svids[]{uint32_t(modeDisplayPortSvid) << 16};
    uint32_t modes[]{(uint32_t(DisplayPortPins::D) << 16) | (1u << 6) | 6u};
    uint32_t status[]{(1u << 7) | 2u};
    ack(port, modeDiscoverIdentity, identity, 3);
    ack(port, modeDiscoverSvids, svids, 1);
    ack(port, modeDiscoverModes, modes, 1);
    ack(port, modeEnter);
    ack(port, modeDpStatus, status, 1);
    ack(port, modeDpConfigure);
    assert(video.routed && video.hpd && port.lastAlternateModeResult().status == AlternateModeStatus::Active);
    assert(port.releaseAlternateMode(AlternateMode::DisplayPort).status == AlternateModeStatus::Accepted);
    ack(port, modeExit);
    assert(!video.routed && port.alternateModeOwner() == AlternateMode::None);

    assert(port.requestAlternateMode(AlternateMode::DisplayPort).status == AlternateModeStatus::Accepted);
    port.poll();
    timeMs += 300;
    port.poll();
    assert(port.lastAlternateModeResult().status == AlternateModeStatus::Timeout);
    assert(port.alternateModeOwner() == AlternateMode::None);
    std::puts("PTN5110 host: shared DP policy through native SDK events and timeout passed");
}
