/**
 * @file usbpd/ptn5110.hpp
 * @brief PTN5110 binding for board startup and shared USB-C mode policy.
 *
 * The firmware uses usbpd::Port. Board glue supplies a pd_phy_*_config_t and keeps it alive
 * with the controller. The base member must be the first member of the platform structure.
 */
#pragma once

#include "usbpd/alternate_mode_policy.hpp"
#include "usbpd/port.hpp"
#include "usb_pd.h"

namespace usbpd
{
/** @brief Board power and identity properties consumed by the PTN5110 policy adapter. */
struct Ptn5110Board
{
    uint32_t (*millis)(); ///< Wrap-safe timestamp in milliseconds.
    bool (*source5v)(bool enable) = nullptr; ///< Board's regulated 5 V Source supply switch.
    uint16_t milliamps = 500; ///< Board current limit at 5 V.
    bool source = false; ///< True for Source/DFP. False for Sink/UFP.
    const uint32_t* identityVdos = nullptr; ///< Board's allocated VID, Product VDO and optional identity data.
    uint8_t identityCount = 0; ///< Number of Identity data objects, excluding the VDM header.
};

/** @brief Drive the native PTN5110 PD engine and reuse the common C++ mode policy. */
class Ptn5110 final : public Controller, public AlternateModePolicy
{
  public:
    /**
     * @brief Bind a platform PHY configuration that starts with pd_phy_config_t.
     * @param phy Base of the initialized platform-specific PHY configuration.
     * @param board Clock, power and identity callbacks.
     * @param dp Optional board DisplayPort path.
     * @param extra Optional routes for the remaining generic modes.
     */
    Ptn5110(pd_phy_config_t& phy, Ptn5110Board board, DisplayPortHardware* dp = nullptr,
            AlternateModeBackends extra = {});
    /** @brief Stop protocol and controller activity before releasing the borrowed board paths. */
    ~Ptn5110() override;
    Ptn5110(const Ptn5110&) = delete;
    Ptn5110& operator=(const Ptn5110&) = delete;

    /** @copydoc Controller::start */
    bool start(Identity identity) override;
    /** @copydoc Controller::poll */
    void poll() override;
    /** @copydoc Controller::state */
    State state() const override;
    /** @copydoc Controller::modes */
    AlternateModePolicy* modes() override { return this; }

  private:
    /**
     * @brief Translate one native policy notification.
     * @param context Borrowed PTN5110 instance that owns the callback.
     * @param event NXP DPM event code.
     * @param data Event-specific data, borrowed until this callback returns.
     * @return SDK status. Unsupported power requests are reported as errors.
     */
    static pd_status_t callback(void* context, uint32_t event, void* data);

    /**
     * @brief Connect the default fixed Source supply.
     * @param context PTN5110 instance whose board controls VBUS.
     * @param progress SDK power transition phase. This fixed rail uses the same setting throughout.
     * @return SDK result from the source switch operation.
     */
    static pd_status_t sourceDefault(void* context, uint8_t progress);
    /**
     * @brief Connect the Source rail after accepting a fixed request.
     * @param context PTN5110 instance whose board controls VBUS.
     * @param rdo Previously validated request. Voltage always remains 5 V.
     * @return SDK result from the source switch operation.
     */
    static pd_status_t sourceRequested(void* context, pd_rdo_t rdo);
    /**
     * @brief Disconnect the Source supply.
     * @param context PTN5110 instance whose board controls VBUS.
     * @param progress SDK power transition phase. All phases open the switch.
     * @return SDK result from disabling the power path.
     */
    static pd_status_t sourceOff(void* context, uint8_t progress);
    /**
     * @brief Enable the TCPC Sink switch at Type-C default power.
     * @param context PTN5110 instance controlling the sink path.
     * @param current Advertised Rp current level. The board limits its own load.
     * @param progress SDK power transition phase.
     * @return SDK result from switching to the Sink path.
     */
    static pd_status_t sinkDefault(void* context, uint8_t current, uint8_t progress);
    /**
     * @brief Maintain the TCPC Sink switch after the PD power transition.
     * @param context PTN5110 instance controlling the sink path.
     * @param rdo Accepted fixed 5 V request. The hardware switch does not set current.
     * @return SDK result from switching to the Sink path.
     */
    static pd_status_t sinkRequested(void* context, pd_rdo_t rdo);
    /**
     * @brief Open the TCPC Sink switch.
     * @param context PTN5110 instance controlling the sink path.
     * @param progress SDK power transition phase. All phases open the switch.
     * @return SDK result from disabling the power path.
     */
    static pd_status_t sinkOff(void* context, uint8_t progress);

    /**
     * @brief Apply one mutually exclusive VBUS power direction.
     * @param source True to drive VBUS from the board's fixed 5 V supply.
     * @param sink True to enable the TCPC Sink FET. Use false for both to open the switches.
     * @return SDK result or error from the board's supply callback.
     */
    pd_status_t powerPath(bool source, bool sink);

    /**
     * @brief Decode and reply to a partner's Structured VDM.
     * @param[in,out] request SDK request whose reply status and payload are supplied synchronously.
     */
    void receiveMode(pd_svdm_command_request_t& request);
    /**
     * @brief Normalize a matched VDM transaction using the staged command context.
     * @param success True when the SDK delivered a successful completion.
     * @param result Parsed SDK payload, word count and outcome.
     */
    void completeMode(bool success, const pd_svdm_command_result_t& result);
    /**
     * @brief Report actual PHY completion of a responder's transmitted ACK.
     * @param sent ACK header and transmit outcome from the SDK.
     */
    void sentMode(const pd_svdm_sent_t& sent);

    /** @copydoc AlternateModePolicy::modeLink */
    ModeLink modeLink() const override;
    uint32_t modeTime() const override { return board_.millis(); }
    bool sendMode(ModeSop sop, uint8_t command, uint16_t svid, uint8_t index,
                  AlternateModeEnter data) override;
    bool replyMode(uint32_t header, bool ack, uint32_t vdo) override;
    void setModeEntered(bool entered) override { entered_ = entered; }
    bool supportsMode(AlternateMode mode) const override;
    void scheduleModeRecovery() override { recovery_ = true; }
    bool modeRecoveryPending() const override { return recovery_; }
    /**
     * @brief Confirm that a received DisplayPort-family SVID owns the route.
     * @param svid Standard or vendor identifier in the incoming packet.
     * @return True when the exact SVID belongs to the active DP-style mode.
     */
    bool ownsDp(uint16_t svid) const;

    pd_phy_config_t& phy_; ///< Borrowed configuration, including its platform extension.
    const Ptn5110Board board_; ///< Fixed board policy and callback lifetime.
    pd_handle handle_ = nullptr; ///< Native SDK instance.
    pd_instance_config_t config_{}; ///< Persistent native instance configuration.
    pd_power_port_config_t power_{}; ///< Persistent fixed-PDO configuration.
    uint32_t pdo_ = 0; ///< First and only PDO, in USB PD wire format.
    uint32_t sinkRequest_ = 0; ///< RDO made from the partner's first fixed PDO.
    pd_svdm_command_request_t* responder_ = nullptr; ///< Valid only during a DP responder callback.
    uint32_t words_[6]{}; ///< Responder objects kept alive through the SDK transmit call.
    uint32_t pendingVdo_ = 0; ///< Storage borrowed by the SDK until completion.
    uint32_t pendingSince_ = 0; ///< Queue timestamp for the SDK-completion watchdog.
    uint32_t pendingHeader_ = 0; ///< Command, SVID and object position for a queued VDM.
    ModeSop pendingSop_ = ModeSop::Partner; ///< Address of the current VDM.
    ModeReply lastReply_ = ModeReply::Timeout; ///< Completion of the latest VDM exchange.
    bool entered_ = false; ///< Shared policy has an entered device mode.
    bool recovery_ = false; ///< Hard Reset has been deferred until the SDK returns.
    bool cableResponded_ = false; ///< Received a matching response from the cable.
    bool hadContract_ = false; ///< Previous poll had an explicit contract.
    bool previousDfp_ = false; ///< Data role at the last successful poll.
    uint8_t cableTries_ = 0; ///< Application Identity attempts for the current attachment.
    uint32_t cableAttemptAt_ = 0; ///< Earliest next cable Identity retry.
};
}
