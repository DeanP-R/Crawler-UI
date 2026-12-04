#include "magni_dashboard/lifter_panel.hpp"

#include <QCheckBox>
#include <QCoreApplication>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QStringList>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <lifter_interfaces/msg/event.hpp>
#include <lifter_interfaces/msg/supervisor_state.hpp>
#include <lifter_interfaces/msg/telemetry.hpp>
#include <lifter_interfaces/srv/command.hpp>
#include <lifter_interfaces/srv/supervised_command.hpp>
#include <lifter_interfaces/srv/supervision.hpp>

#include <array>
#include <cstring>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using lifter_interfaces::msg::Event;
using lifter_interfaces::msg::SupervisorState;
using lifter_interfaces::msg::Telemetry;
using lifter_interfaces::srv::Command;
using lifter_interfaces::srv::SupervisedCommand;
using lifter_interfaces::srv::Supervision;
using Cmd = Command::Request;
using Lease = Supervision::Request;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;

constexpr auto renewalInterval = 150ms;
constexpr auto leaseDuration = 750ms;
constexpr auto serviceTimeout = 300ms;
constexpr auto sampleTimeout = 450ms;

// The pinned ROS contract has no commissioning-gate readback.
constexpr bool positioningCommissioned = false;
constexpr bool trackingCommissioned = false;

enum FirmwareState : uint8_t { Idle = 0, Homing = 1, Moving = 2, Tracking = 3,
                               Fault = 5, HomeCandidate = 6 };
enum EventCode : uint8_t { Ack = 0x80, Nack = 0x81, HomeComplete = 0x83,
                          MoveComplete = 0x84, FirmwareFault = 0x85,
                          Candidate = 0x89, LinkError = 0xe0, Cancelled = 0xe1,
                          StopVerified = 0xe2 };

template<class Service>
struct Request
{
  using Client = rclcpp::Client<Service>;
  std::optional<typename Client::FutureAndRequestId> future;
  Clock::time_point sent;

  void cancel(const typename Client::SharedPtr &client)
  {
    if (future) {
      client->remove_pending_request(future->request_id);
      future.reset();
    }
  }

  void send(const typename Client::SharedPtr &client,
            const std::shared_ptr<typename Service::Request> &message)
  {
    sent = Clock::now();
    future.emplace(client->async_send_request(message));
  }

  typename Service::Response::SharedPtr take(const typename Client::SharedPtr &client,
                                             bool &timedOut)
  {
    timedOut = future && Clock::now() - sent >= serviceTimeout;
    if (timedOut) {
      cancel(client);
    }
    if (!future || future->wait_for(0ms) != std::future_status::ready) {
      return {};
    }
    auto result = future->get();
    future.reset();
    return result;
  }
};

class LifterPanel : public QWidget
{
public:
  explicit LifterPanel(const rclcpp::Node::SharedPtr &node) : node_(node)
  {
    setObjectName("dashboard");
    buildUi();
    supervision_ = node_->create_client<Supervision>("lifter/supervision");
    commands_ = node_->create_client<SupervisedCommand>("lifter/supervised_command");
    recovery_ = node_->create_client<Command>("lifter/command");
    telemetry_ = node_->create_subscription<Telemetry>("lifter/telemetry", rclcpp::QoS(1),
      [this](Telemetry::ConstSharedPtr sample, const rclcpp::MessageInfo &info) {
        if (matches(telemetrySource_, info)) {
          const auto now = Clock::now();
          if (sample_ && now - received_ >= sampleTimeout) {
            loseLink("Telemetry expired");
          }
          if (sample_ && rclcpp::Time(sample->stamp) <= rclcpp::Time(sample_->stamp)) {
            return;
          }
          if (sample_ && sample_->state == HomeCandidate && sample->state != HomeCandidate) {
            clearCandidate();
          }
          if (sample_ && sample_->state == Fault && sample->state != Fault) {
            fault_.reset();
          }
          sample_ = sample;
          received_ = now;
        }
      });
    events_ = node_->create_subscription<Event>("lifter/events", 50,
      [this](Event::ConstSharedPtr event, const rclcpp::MessageInfo &info) {
        if (matches(eventSource_, info)) {
          onEvent(*event);
        }
      });

    connect(QCoreApplication::instance(), &QCoreApplication::aboutToQuit, this, [this] {
      timer_.stop();
      if (rclcpp::ok()) {
        release();
      }
    });
    connect(&timer_, &QTimer::timeout, this, [this] { tick(); });
    timer_.setTimerType(Qt::PreciseTimer);
    timer_.start(25);
    render();
  }

private:
  struct Operation
  {
    uint8_t code;
    int value;
    std::optional<uint8_t> sequence;
    Clock::time_point expires;
    bool admitted = false;
  };

  void buildUi()
  {
    auto *layout = new QHBoxLayout(this);
    auto *status = new QGroupBox("Lifter status");
    auto *readouts = new QFormLayout(status);
    const std::array<const char *, 10> labels{
      "Connection", "Operator supervision", "Operating state", "Homing", "Encoder",
      "Live ToF", "Target standoff", "Tracking", "Active faults", "Motor drive"};
    for (std::size_t i = 0; i < labels.size(); ++i) {
      values_[i] = new QLabel("Unknown");
      values_[i]->setWordWrap(true);
      values_[i]->setTextFormat(Qt::PlainText);
      readouts->addRow(labels[i], values_[i]);
    }
    layout->addWidget(status, 1);

    auto *actions = new QGroupBox("Lifter controls");
    auto *form = new QFormLayout(actions);
    auto button = [this](const QString &label, auto callback) {
      auto *control = new QPushButton(label);
      connect(control, &QPushButton::clicked, this, callback);
      return control;
    };
    arm_ = button("Arm", [this] { arm(); });
    disarm_ = button("Disarm", [this] { release(); });
    form->addRow(arm_, disarm_);
    home_ = button("Home", [this] { issue(Cmd::HOME); });
    form->addRow(home_);
    verify_ = new QCheckBox("I independently verified the upper reference and backoff");
    form->addRow(verify_);
    confirm_ = button("Confirm home reference", [this] { issue(Cmd::CONFIRM); });
    connect(verify_, &QCheckBox::toggled, this, [this] { render(); });
    form->addRow(confirm_);
    position_ = new QSpinBox;
    position_->setRange(std::numeric_limits<int32_t>::min(), std::numeric_limits<int32_t>::max());
    position_->setSuffix(" counts");
    form->addRow("Position / offset", position_);
    absolute_ = button("Move absolute", [this] { issue(Cmd::MOVE_ABSOLUTE, position_->value()); });
    relative_ = button("Move relative", [this] { issue(Cmd::MOVE_RELATIVE, position_->value()); });
    form->addRow(absolute_, relative_);
    target_ = new QSpinBox;
    target_->setRange(1, 2000);
    target_->setValue(10);
    target_->setSuffix(" mm");
    setTarget_ = button("Set standoff", [this] { issue(Cmd::STANDOFF, target_->value()); });
    form->addRow(target_, setTarget_);
    track_ = button("Start tracking", [this] { issue(Cmd::TRACK); });
    hold_ = button("HOLD", [this] { issue(Cmd::HOLD); });
    form->addRow(track_, hold_);
    stop_ = button("Lifter STOP", [this] { issue(Cmd::STOP); });
    stop_->setStyleSheet("background: #922f37; color: white;");
    clear_ = button("Clear fault", [this] { issue(Cmd::CLEAR); });
    form->addRow(stop_, clear_);
    auto *gates = new QLabel("Commissioning gates closed for positioning and tracking.");
    gates->setWordWrap(true);
    form->addRow(gates);
    outcome_ = new QLabel;
    outcome_->setWordWrap(true);
    outcome_->setTextFormat(Qt::PlainText);
    form->addRow(outcome_);
    layout->addWidget(actions, 1);
  }

  std::optional<Gid> source(const char *topic)
  {
    const auto publishers = node_->get_publishers_info_by_topic(
      rclcpp::expand_topic_or_service_name(topic, node_->get_name(), node_->get_namespace()));
    if (publishers.size() != 1 || publishers.front().node_name() != "lead_screw_lifter" ||
        publishers.front().node_namespace() != node_->get_namespace()) {
      return {};
    }
    return publishers.front().endpoint_gid();
  }

  static bool matches(const std::optional<Gid> &source, const rclcpp::MessageInfo &info)
  {
    return source && std::memcmp(source->data(), info.get_rmw_message_info().publisher_gid.data,
                                 source->size()) == 0;
  }

  void checkSources()
  {
    auto telemetry = source("lifter/telemetry");
    auto supervisor = source("lifter/supervisor");
    auto events = source("lifter/events");
    if (telemetry != telemetrySource_ || supervisor != supervisorSource_ || events != eventSource_) {
      if (telemetrySource_ || supervisorSource_ || eventSource_) {
        loseLink("Bridge publishers changed");
      }
      telemetrySource_ = telemetry;
      eventSource_ = events;
      if (supervisor != supervisorSource_) {
        supervisorState_.reset();
        // Re-subscribe once its source is known. A retained state may have arrived
        // before discovery identified the publisher.
        supervisorSource_ = supervisor;
        recreateSupervisor();
      }
    }
  }

  void recreateSupervisor()
  {
    supervisor_.reset();
    if (supervisorSource_) {
      supervisor_ = node_->create_subscription<SupervisorState>("lifter/supervisor",
        rclcpp::QoS(1).transient_local(),
        [this](SupervisorState::ConstSharedPtr state, const rclcpp::MessageInfo &info) {
          if (matches(supervisorSource_, info)) {
            supervisorState_ = state;
            driveConfirmationInvalidated_ = false;
            if (state->state != SupervisorState::ARMED) {
              if (!session_.empty()) {
                dropLease();
              }
              clearCandidate();
              standoff_.reset();
            }
          }
        });
    }
  }

  bool connected() const
  {
    return telemetrySource_ && supervisorSource_ && eventSource_ && sample_ &&
           Clock::now() - received_ < sampleTimeout && supervision_->service_is_ready() &&
           commands_->service_is_ready() && recovery_->service_is_ready();
  }

  bool ownsLease() const
  {
    return connected() && supervisorState_ && supervisorState_->state == SupervisorState::ARMED &&
           !session_.empty() && Clock::now() + 70ms < leaseDeadline_;
  }

  bool driveOff() const
  {
    return connected() && supervisorState_ && supervisorState_->drive_off_confirmed &&
           !driveConfirmationInvalidated_ && (sample_->state == Idle || sample_->state == Fault);
  }

  bool freshAfterDriveEvidence() const
  {
    return driveOff() && rclcpp::Time(sample_->stamp) >= rclcpp::Time(supervisorState_->stamp);
  }

  void clearCandidate()
  {
    candidate_.reset();
    verify_->setChecked(false);
  }

  void dropLease()
  {
    leaseRequest_.cancel(supervision_);
    session_.clear();
    challenge_.clear();
    clearCandidate();
    standoff_.reset();
  }

  void loseLink(const QString &reason)
  {
    dropLease();
    sample_.reset();
    driveConfirmationInvalidated_ = true;
    fault_.reset();
    if (!operation_ || operation_->code != Cmd::STOP) {
      cancelOperation();
    }
    outcome_->setText(reason + ". Recheck lifter status before rearming.");
  }

  void arm()
  {
    if (!canArm()) {
      return;
    }
    auto request = std::make_shared<Lease>();
    request->operation = Lease::ARM;
    arming_ = true;
    leaseRequest_.send(supervision_, request);
    outcome_->setText("Arm requested");
    render();
  }

  bool canArm() const
  {
    return freshAfterDriveEvidence() && sample_->state == Idle &&
           (supervisorState_->state == SupervisorState::DISARMED ||
            supervisorState_->state == SupervisorState::FAULTED) &&
           !leaseRequest_.future && session_.empty() && !operation_;
  }

  void release()
  {
    if (!session_.empty() && supervision_->service_is_ready()) {
      auto request = std::make_shared<Lease>();
      request->operation = Lease::RELEASE;
      request->session = session_;
      supervision_->remove_pending_request(supervision_->async_send_request(request).request_id);
    }
    dropLease();
    cancelOperation();
    driveConfirmationInvalidated_ = true;
    outcome_->setText("Disarmed locally. Awaiting bridge drive-off confirmation.");
    render();
  }

  void updateLease(Clock::time_point now)
  {
    bool timedOut = false;
    const auto response = leaseRequest_.take(supervision_, timedOut);
    if (timedOut || (response && (!response->accepted || response->session.empty() ||
                                response->challenge.empty() ||
                                (!session_.empty() && response->session != session_)))) {
      dropLease();
      outcome_->setText(timedOut ? "Supervision response timed out" :
        QString::fromStdString(response->message));
      return;
    }
    if (response) {
      leaseDeadline_ = (session_.empty() ? leaseRequest_.sent : challengeRequestTime_) +
        leaseDuration;
      session_ = response->session;
      challenge_ = response->challenge;
      challengeRequestTime_ = leaseRequest_.sent;
      if (arming_) {
        outcome_->setText("Operator lease acquired");
        arming_ = false;
      }
    }
    if (session_.empty()) {
      return;
    }
    if (now >= leaseDeadline_) {
      dropLease();
      outcome_->setText("Local operator lease expired");
    } else if (!leaseRequest_.future && now - leaseRequest_.sent >= renewalInterval) {
      auto request = std::make_shared<Lease>();
      request->operation = Lease::RENEW;
      request->session = session_;
      request->challenge = std::exchange(challenge_, {});
      leaseRequest_.send(supervision_, request);
    }
  }

  bool allowed(uint8_t code) const
  {
    if (code == Cmd::STOP) {
      return recovery_->service_is_ready();
    }
    if (!connected() || operation_) {
      return false;
    }
    if (code == Cmd::CLEAR) {
      return freshAfterDriveEvidence() && sample_->state == Fault && session_.empty();
    }
    if (!ownsLease()) {
      return false;
    }
    switch (code) {
      case Cmd::HOME: return sample_->state == Idle;
      case Cmd::CONFIRM:
        return sample_->state == HomeCandidate && candidate_ && verify_->isChecked();
      case Cmd::MOVE_ABSOLUTE:
      case Cmd::MOVE_RELATIVE:
        return positioningCommissioned && sample_->state == Idle && sample_->homed;
      case Cmd::TRACK:
        return trackingCommissioned && sample_->state == Idle && sample_->homed &&
               sample_->distance_valid && sample_->distance_fresh;
      case Cmd::STANDOFF: return sample_->state == Idle;
      case Cmd::HOLD: return sample_->state == Tracking;
      default: return false;
    }
  }

  void cancelOperation()
  {
    operation_.reset();
    commandRequest_.cancel(commands_);
    recoveryRequest_.cancel(recovery_);
    earlyEvents_.clear();
  }

  void issue(uint8_t code, int value = 0)
  {
    if (!allowed(code)) {
      return;
    }
    if (code == Cmd::STOP) {
      cancelOperation();
      dropLease();
      driveConfirmationInvalidated_ = true;
    }

    operation_ = Operation{code, value, {}, Clock::now() + 1500ms};
    if (code == Cmd::STOP || code == Cmd::CLEAR) {
      auto request = std::make_shared<Cmd>();
      request->command = code;
      recoveryRequest_.send(recovery_, request);
    } else {
      auto request = std::make_shared<SupervisedCommand::Request>();
      request->session = session_;
      request->command = code;
      request->value = value;
      request->candidate_sequence = candidate_.value_or(0);
      commandRequest_.send(commands_, request);
      if (code == Cmd::HOME || code == Cmd::MOVE_ABSOLUTE ||
          code == Cmd::MOVE_RELATIVE || code == Cmd::TRACK) {
        driveConfirmationInvalidated_ = true;
      }
      if (code == Cmd::CONFIRM) {
        clearCandidate();
      }
    }
    outcome_->setText("Request sent. Awaiting bridge dispatch.");
    render();
  }

  void finish(const QString &message)
  {
    operation_.reset();
    outcome_->setText(message);
  }

  void unknownOutcome(const QString &message)
  {
    dropLease();
    driveConfirmationInvalidated_ = true;
    finish(message);
  }

  void onEvent(const Event &event)
  {
    if (event.code == LinkError) {
      loseLink("Bridge reported a link or operation timeout");
      return;
    }
    if (event.code == FirmwareFault) {
      fault_ = event;
      clearCandidate();
      dropLease();
      driveConfirmationInvalidated_ = true;
    }
    if (candidate_ && event.sequence == *candidate_ && event.code == Cancelled) {
      clearCandidate();
    }
    if (!operation_) {
      return;
    }
    if (!operation_->sequence) {
      if (earlyEvents_.size() < 64) {
        earlyEvents_.push_back(event);
      }
      return;
    }
    if (event.sequence != *operation_->sequence) {
      return;
    }
    const auto code = operation_->code;
    switch (event.code) {
      case Nack:
        finish(QString("Firmware rejected command. Reason %1 (sequence %2).")
          .arg(event.flags).arg(event.sequence));
        break;
      case Cancelled:
        finish("Bridge cancelled the operation");
        break;
      case Candidate:
        if (code == Cmd::HOME) {
          candidate_ = event.sequence;
          finish(QString("Home candidate %1 is awaiting independent reference confirmation.")
            .arg(event.sequence));
        }
        break;
      case HomeComplete:
        if (code == Cmd::CONFIRM) {
          finish("Home reference confirmed by firmware");
        }
        break;
      case MoveComplete:
        if (code == Cmd::MOVE_ABSOLUTE || code == Cmd::MOVE_RELATIVE) {
          finish(QString("Positioning complete at %1 counts").arg(event.value));
        }
        break;
      case StopVerified:
        if (code == Cmd::STOP) {
          finish("STOP complete. Firmware verified drive-off.");
        }
        break;
      case Ack:
        operation_->admitted = true;
        if (code == Cmd::STANDOFF) {
          standoff_ = operation_->value;
          finish("Firmware accepted the requested standoff");
        } else {
          outcome_->setText(QString("Firmware admitted command (sequence %1). Awaiting outcome.")
            .arg(event.sequence));
        }
        break;
      default:
        break;
    }
  }

  template<class Service>
  void checkCommand(Request<Service> &request, const typename Request<Service>::Client::SharedPtr &client)
  {
    bool timedOut = false;
    const auto response = request.take(client, timedOut);
    if (timedOut) {
      unknownOutcome("Dispatch outcome unknown. Use Lifter STOP before retrying.");
    } else if (response && operation_) {
      if (!response->queued) {
        const auto message = QString::fromStdString(response->message);
        if (message.contains("outcome unknown")) {
          unknownOutcome(message);
        } else {
          finish(message);
        }
      } else {
        operation_->sequence = response->sequence;
        operation_->expires = request.sent + (operation_->code == Cmd::HOME ? 18s :
          operation_->code == Cmd::MOVE_ABSOLUTE || operation_->code == Cmd::MOVE_RELATIVE ?
          10s : 2s);
        outcome_->setText(QString("Bridge dispatched sequence %1. Awaiting firmware.")
          .arg(response->sequence));
        auto buffered = std::exchange(earlyEvents_, {});
        for (const auto &event : buffered) {
          if (operation_) {
            onEvent(event);
          }
        }
      }
    }
  }

  void updateOperation(Clock::time_point now)
  {
    checkCommand(commandRequest_, commands_);
    checkCommand(recoveryRequest_, recovery_);
    if (!operation_) {
      earlyEvents_.clear();
      return;
    }
    if (now >= operation_->expires) {
      unknownOutcome("Operation outcome unknown. Use Lifter STOP before retrying.");
      return;
    }
    if (!operation_->admitted || !connected()) {
      return;
    }
    if (operation_->code == Cmd::TRACK && sample_->state == Tracking) {
      finish("Tracking active");
    } else if (operation_->code == Cmd::HOLD && sample_->state == Idle) {
      finish("HOLD complete. Tracking exited.");
    } else if (operation_->code == Cmd::CLEAR && sample_->state == Idle && !sample_->homed) {
      finish("Fault cleared. Explicit arm and home required.");
    }
  }

  void tick()
  {
    const auto now = Clock::now();
    if (now >= nextDiscovery_) {
      checkSources();
      nextDiscovery_ = now + 100ms;
    }
    if (connected()) {
      updateLease(now);
    } else if (sample_ || !session_.empty() || leaseRequest_.future) {
      loseLink("Telemetry stale or ROS bridge unavailable");
    }
    updateOperation(now);
    render();
  }

  void render()
  {
    const bool online = connected();
    values_[0]->setText(online ? "Connected · telemetry current" : "Unavailable · waiting for current telemetry");
    for (std::size_t i = 1; i < values_.size(); ++i) {
      values_[i]->setText("Unknown");
    }
    if (online) {
      if (supervisorState_) {
        const QStringList states{"Disarmed", "Armed", "Lease expired", "STOP pending", "Faulted"};
        values_[1]->setText(states.value(supervisorState_->state, "Unknown") +
          (ownsLease() ? " · this dashboard" : "") + "\n" +
          QString::fromStdString(supervisorState_->reason));
      }
      const QStringList states{"Idle", "Homing", "Moving", "Tracking", "Stopping", "Fault", "Home candidate"};
      values_[2]->setText(states.value(sample_->state, "Unknown"));
      values_[3]->setText(sample_->homed ? "Homed" :
        sample_->state == HomeCandidate ? (candidate_ ? QString("Candidate %1").arg(*candidate_) :
        "Candidate sequence unavailable") : "Unreferenced");
      values_[4]->setText(QString("%1 counts / %2 mm (provisional)%3")
        .arg(sample_->encoder_counts).arg(sample_->encoder_mm, 0, 'f', 2)
        .arg(sample_->homed ? "" : " · unreferenced"));
      values_[5]->setText(QString("%1 mm · %2 · %3").arg(sample_->distance_mm)
        .arg(sample_->distance_valid ? "valid" : "invalid")
        .arg(sample_->distance_fresh ? "fresh" : "stale"));
      if (standoff_ && ownsLease()) {
        values_[6]->setText(QString("%1 mm · last request acknowledged").arg(*standoff_));
      }
      values_[7]->setText(sample_->state == Tracking ? "Active" : "Inactive");
      values_[8]->setText(fault_ ? QString("Code %1 · sequence %2 · encoder %3 counts")
          .arg(fault_->flags).arg(fault_->sequence).arg(fault_->value) :
        sample_->state == Fault ? "Active · code unavailable" : "None reported");
      values_[9]->setText(driveOff() ? "Drive-off confirmed" : "Drive-off unconfirmed");
    }
    arm_->setEnabled(canArm());
    disarm_->setEnabled(!session_.empty() || leaseRequest_.future.has_value());
    home_->setEnabled(allowed(Cmd::HOME));
    verify_->setEnabled(ownsLease() && sample_->state == HomeCandidate && candidate_ && !operation_);
    confirm_->setEnabled(allowed(Cmd::CONFIRM));
    absolute_->setEnabled(allowed(Cmd::MOVE_ABSOLUTE));
    relative_->setEnabled(allowed(Cmd::MOVE_RELATIVE));
    position_->setEnabled(absolute_->isEnabled() || relative_->isEnabled());
    setTarget_->setEnabled(allowed(Cmd::STANDOFF));
    target_->setEnabled(setTarget_->isEnabled());
    track_->setEnabled(allowed(Cmd::TRACK));
    hold_->setEnabled(allowed(Cmd::HOLD));
    stop_->setEnabled(allowed(Cmd::STOP));
    clear_->setEnabled(allowed(Cmd::CLEAR));
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<Supervision>::SharedPtr supervision_;
  rclcpp::Client<SupervisedCommand>::SharedPtr commands_;
  rclcpp::Client<Command>::SharedPtr recovery_;
  rclcpp::Subscription<Telemetry>::SharedPtr telemetry_;
  rclcpp::Subscription<SupervisorState>::SharedPtr supervisor_;
  rclcpp::Subscription<Event>::SharedPtr events_;
  std::optional<Gid> telemetrySource_, supervisorSource_, eventSource_;
  Telemetry::ConstSharedPtr sample_;
  SupervisorState::ConstSharedPtr supervisorState_;
  Clock::time_point received_{}, nextDiscovery_{}, leaseDeadline_{}, challengeRequestTime_{};
  std::string session_, challenge_;
  Request<Supervision> leaseRequest_;
  Request<SupervisedCommand> commandRequest_;
  Request<Command> recoveryRequest_;
  std::optional<Operation> operation_;
  std::vector<Event> earlyEvents_;
  std::optional<Event> fault_;
  std::optional<uint8_t> candidate_;
  std::optional<int> standoff_;
  bool driveConfirmationInvalidated_ = true;
  bool arming_ = false;

  QTimer timer_;
  std::array<QLabel *, 10> values_;
  QLabel *outcome_;
  QCheckBox *verify_;
  QSpinBox *position_, *target_;
  QPushButton *arm_, *disarm_, *home_, *confirm_, *absolute_, *relative_, *setTarget_,
    *track_, *hold_, *stop_, *clear_;
};
}

QWidget *createLifterPanel(const rclcpp::Node::SharedPtr &node)
{
  return new LifterPanel(node);
}
