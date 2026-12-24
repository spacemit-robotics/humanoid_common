/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file service.h
 * @brief Operator requests and control leases; FSM remains in control
 */
#ifndef SERVICE_H
#define SERVICE_H
#include <cstdint>
#include <deque>
#include <functional>
#include <future>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "protocol.h"
#include "robot_base.h"
namespace operator_service {
struct TeleopConfig {
    double deadzone = 0.06;
    Velocity acceleration{1.0, 1.0, 2.0};
    Velocity deceleration{2.0, 2.0, 4.0};
    std::optional<Velocity> slow_limits;
    std::optional<Velocity> fast_limits;
};
struct BoothStep {
    std::string id, label, action, text;
    std::vector<std::string> aliases;
};
struct Config {
    bool full_audio = false;
    std::string booth_title;
    std::vector<BoothStep> booth_steps;
    std::string robot;
    bool terminal_only = true;
    std::string bind_address = "127.0.0.1";
    uint16_t port = 8765;
    std::string public_url;
    // An explicit NetworkManager UUID takes precedence over lookup by connection ID.
    std::string hotspot_profile_name;
    std::string hotspot_profile_uuid;
    std::string token;
    std::string control_token;
    bool managed_motion = false;
    std::string voice_token, navigation_token;
    std::map<std::string, std::vector<std::string>> voice_action_routes;
    std::map<std::string, std::string> policy_prerequisites;
    std::map<std::string, std::vector<std::string>> voice_actions;
    std::string admin_password_hash;
    std::string connection_file;
    std::string credential_file;
    std::string qr_file;
    std::string web_root;
    std::string action_preview_root;
    std::map<std::string, std::string> preview_paths;
    uint16_t preview_port = 0;
    std::string asr_host, asr_token;
    uint16_t asr_port = 0;
    int voice_chat_port = 0;  // >0 时网页显示「语音对话」，链到同一主机这个端口的 http 入口
    double heartbeat_hz = 20;
    double status_timeout = 0.6;
    double request_timeout = 15;
    int lease_ms = 1000;
    Velocity velocity_step{0.1, 0.1, 0.1};
    TeleopConfig teleop;
    std::vector<Policy> policies;
    robot_base::EnvironmentSet seat_environments{false, false};
    std::string sim_startup_file;
    bool trajectory_enabled = false;
    std::vector<Action> actions;
    // enabled_in of policies and of their actions, keyed by policy name; the
    // standalone trajectory catalog uses the empty key. Clients only receive
    // the entries enabled in the environment reported by the driver.
    std::map<std::string, robot_base::EnvironmentSet> policy_environments;
    std::map<std::string, std::map<std::string, robot_base::EnvironmentSet>> action_environments;
    std::map<std::string, robot_base::EnvironmentSet> planner_environments;  // Keyed by planner name.
    std::vector<std::string> joint_names;
    std::string feedback_frame_id;
    std::map<std::pair<std::string, std::string>, uint32_t> sim_goals;  // (planner, preset) -> goal bit
};
Config LoadConfig(const std::string &path);
using ProfileQuery = std::function<std::string(const std::vector<std::string> &)>;
void ResolveHotspotProfile(Config *config, bool real, const ProfileQuery &query = {});
std::string DefaultConnectionFile(const std::string &robot);
void ValidateCredentialRoles(const Config &config);
void PreparePairing(Config *config);
std::string Secret();
std::string PairingSvg(const std::string &url);
std::string PairingUrl(const Config &config);
class Service {
public:
    explicit Service(Config config);
    uint64_t Open(std::string preview_ticket = {}, bool from_hotspot = false);
    void Disconnect(uint64_t session);
    Json Handle(uint64_t session, const Json &request);
    void Tick();
    void UpdateFeedback(const robot_base::RobotFeedback &sample);
    void UpdateStatus(const robot_base::ControlStatus &status, const robot_base::FaultStatus &fault);
    Status Snapshot(uint64_t session = 0) const;
    Json StatusMessage(uint64_t session) const;
    RobotFeedback FeedbackSnapshot() const;
    bool FeedbackSubscribed(uint64_t session) const;
    Json Catalog() const;
    /** @brief Changes whenever Catalog() would return different entries. */
    uint64_t CatalogRevision() const { return catalog_revision_; }
    robot_base::Command Command() const;
    void MarkCommandSent() { command_sent_ = true; }
    uint64_t AcknowledgeSequence() const { return acknowledge_sequence_; }
    bool Authenticated(uint64_t session) const;
    std::optional<uint64_t> InstructionSession(uint64_t session) const;
    bool PreviewAuthorized(const std::string &ticket) const;
    std::string PreviewPath() const;
    std::optional<std::string> TakeBoothNarration(const std::string &ticket);
    bool TakeAudioTicket(const std::string &ticket, const std::string &kind);
    const Config &Configuration() const { return config_; }

private:
    std::string audio_ticket_, audio_kind_;
    double audio_until_ = 0;
    std::string booth_ticket_, booth_text_;
    double booth_until_ = 0;
    uint64_t booth_sequence_ = 0;
    enum class Source { Manual, Voice, Navigation };
    struct Session {
        Source source = Source::Manual;
        bool from_hotspot = false;
        bool hotspot_login = false;
        bool authenticated = false;
        bool admin = false;
        bool voice_monitor = false;
        bool feedback_subscribed = false;
        std::string preview_ticket;
        std::string login_error;
        std::string name;
        uint64_t last_id = 0;
    };
    Json ReplyTo(uint64_t id, bool ok, const std::string &code, const std::string &message,
        const Json &data = Json::object()) const;
    bool Online() const;
    Source OwnerSource() const;
    bool Neutral() const;
    void ObserveMotion(bool restart = false);
    bool Settled(Source source) const;
    void RecordVoiceEvents(const Json &events);
    bool VoiceSwitchMatches() const;
    bool VoicePolicyReady() const;
    bool VoiceReady() const;
    bool CanResumeNavigation() const;
    void RevokeVoice();
    void UpdateAuthority();
    void CancelPendingPlannerStart();
    void CheckSimulationGoal(const robot_base::RobotFeedback &sample, double now);
    void QueuePlanner(bool start, const std::string &name, const std::string &argument);
    void ReleaseControl(const std::string &reason);
    void ClearInput(const std::string &reason, bool immediate);
    void ClearVelocity(bool immediate);
    void AdvanceVelocity(double now);
    Velocity TeleopTarget(const Policy &policy) const;
    bool SelectPreset(const std::string &preset);
    void Finish(const std::string &phase, const std::string &message);
    const Policy *ActivePolicy() const;
    // Velocity range, presets and smoothing in effect: the running planner's, else the policy's.
    const Policy *CommandPolicy() const;
    const Planner *ActivePlanner(const std::string &name) const;
    bool PlannerEnabled(const std::string &planner) const;
    bool PolicyEnabled(const std::string &policy) const;
    bool ActionEnabled(const std::string &policy, const std::string &action) const;
    bool SeatEnabled() const;
    bool CanSitDown() const;
    bool restarting_ = false;
    std::string EnvironmentMessage(const std::string &item) const;
    Config config_;
    std::map<std::string, Policy> planner_profiles_;  // Planner velocity settings, as a Policy.
    uint64_t catalog_revision_ = 0;
    std::map<uint64_t, Session> sessions_;
    uint64_t next_session_ = 0;
    uint64_t owner_ = 0;
    uint64_t authority_revision_ = 1;
    uint64_t voice_session_ = 0;
    struct VoiceEvent {
        double expires;
        Json data;
    };
    std::deque<VoiceEvent> voice_events_;
    bool voice_armed_ = false;
    uint64_t voice_grant_ = 0;
    std::vector<std::string> voice_policies_;
    std::string voice_origin_;  // Return destination for this lease only.
    double voice_until_ = 0;
    bool navigation_paused_ = false;
    std::optional<Source> returning_;
    // Only driver samples captured after the latest neutral transition or handover qualify.
    std::optional<double> neutral_after_unix_s_;
    struct SampleTime {
        double driver_unix_s = 0;
        double arrival_s = 0;
    };
    SampleTime neutral_since_, quiet_since_, last_sample_;
    double lease_until_ = 0;
    double velocity_until_ = 0;
    double velocity_at_ = 0;
    Velocity velocity_input_;
    Velocity target_velocity_;
    bool normalized_input_ = false;
    double status_at_ = -1;
    int status_samples_ = 0;
    double request_until_ = 0;
    double reference_until_ = 0;
    robot_base::ControlStatus status_;
    bool waiting_for_input_ = false;
    uint64_t motion_rearm_sequence_ = 0;
    robot_base::RobotFeedback feedback_;
    double feedback_at_ = 0;
    robot_base::FaultStatus fault_;
    robot_base::Command command_;
    uint64_t acknowledge_sequence_ = 0;
    uint64_t policy_sequence_ = 0;
    uint32_t ended_seat_request_ = 0;
    bool command_sent_ = false;
    std::string teleop_preset_ = "slow";
    uint64_t teleop_preset_sequence_ = 0;
    RequestResult result_;
    std::string pending_target_;
    std::string planner_preset_argument_;
    uint64_t sim_stop_sequence_ = 0;
    double preset_since_ = 0.0;
    std::string sim_goal_label_;
    robot_base::ControlMode source_mode_ = robot_base::ControlMode::POWER_OFF;
    std::future<bool> login_result_;
    uint64_t login_session_ = 0;
    int login_attempts_ = 0;
    double login_window_until_ = 0;
};
} // namespace operator_service
#endif // SERVICE_H
