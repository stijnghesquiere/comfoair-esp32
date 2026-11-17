#include "comfoair.h"

#include <algorithm>
#include <cstring>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::comfoair {

namespace {
constexpr uint8_t BRIDGE_NODE = 0x3a;
constexpr uint8_t UNIT_NODE = 0x01;
constexpr uint32_t RMI_TIMEOUT_MS = 1000;
constexpr uint32_t RMI_REPEAT_MS = 1000;
constexpr uint32_t RMI_SEQUENCE_REUSE_MS = 2000;
constexpr size_t RMI_QUEUE_LIMIT = 24;
}  // namespace

bool Comfoair::queue_rmi(std::vector<uint8_t> data, RmiCallback callback, RmiOrder order) {
  if (data.empty() || data.size() > 255) {
    ESP_LOGW(TAG, "Invalid RMI request length: %zu", data.size());
    return false;
  }
  if (this->rmi_queue_.size() >= RMI_QUEUE_LIMIT) {
    ESP_LOGW(TAG, "RMI command queue is full");
    return false;
  }
  RmiRequest request{std::move(data), std::move(callback), order == RmiOrder::REPEAT};
  if (order == RmiOrder::FOLLOW_UP && this->rmi_phase_ == RmiPhase::READY)
    this->rmi_queue_.push_front(std::move(request));
  else
    this->rmi_queue_.push_back(std::move(request));
  return true;
}

#ifdef USE_COMFOAIR_CONTROLS
bool Comfoair::queue_airflow_commands(size_t option) {
  if (option > 2)
    return false;
  if (this->rmi_queue_.size() > RMI_QUEUE_LIMIT - 2) {
    ESP_LOGW(TAG, "RMI command queue is full");
    return false;
  }

  // Clear the opposite override before starting a one-sided timer.
  switch (option) {
    case 0:
      this->send_command("ventilation_supply_only_reset");
      this->send_command("ventilation_extract_only_reset");
      break;
    case 1:
      this->send_command("ventilation_extract_only_reset");
      this->send_command("ventilation_supply_only");
      break;
    case 2:
      this->send_command("ventilation_supply_only_reset");
      this->send_command("ventilation_extract_only");
      break;
  }
  return true;
}
#endif

bool Comfoair::transmit_rmi_(const std::vector<uint8_t> &data) {
  const bool multi = data.size() > 8;
  CAN_FRAME frame{};
  frame.extended = true;
  frame.id = CanAddress(BRIDGE_NODE, UNIT_NODE, 0, multi, false, true, this->sequence).canID();

  if (!multi) {
    frame.length = data.size();
    std::memcpy(frame.data.uint8, data.data(), data.size());
    return CAN0.sendFrame(frame);
  }

  // Segmented messages carry a sequence byte followed by up to seven payload bytes.
  for (size_t offset = 0; offset < data.size(); offset += 7) {
    const size_t length = std::min<size_t>(7, data.size() - offset);
    const bool last = offset + length == data.size();
    frame.data.uint8[0] = (offset / 7) | (last ? 0x80 : 0x00);
    frame.length = length + 1;
    std::memcpy(frame.data.uint8 + 1, data.data() + offset, length);
    if (!CAN0.sendFrame(frame))
      return false;
  }
  return true;
}

void Comfoair::process_rmi_queue_() {
  if (this->rmi_queue_.empty())
    return;

  const uint32_t now = millis();
  const uint32_t elapsed = now - this->rmi_sent_at_[this->sequence];
  if (this->rmi_phase_ == RmiPhase::WAITING_REPLY) {
    if (elapsed >= RMI_TIMEOUT_MS) {
      ESP_LOGD(TAG, "RMI reply timed out (command 0x%02x)", this->rmi_queue_.front().data[0]);
      this->finish_rmi_(nullptr);
    }
    return;
  }
  if (this->rmi_phase_ == RmiPhase::WAITING_REPEAT && elapsed < RMI_REPEAT_MS)
    return;

  const uint8_t next = (this->sequence + 1) & 0x03;
  // The ID has only two sequence bits. Leave time for stale replies before reuse.
  if ((this->rmi_used_sequences_ & (1 << next)) && now - this->rmi_sent_at_[next] < RMI_SEQUENCE_REUSE_MS)
    return;

  this->sequence = next;
  this->rmi_sent_at_[next] = now;
  this->rmi_used_sequences_ |= 1 << next;
  auto &request = this->rmi_queue_.front();
  if (!this->transmit_rmi_(request.data)) {
    ESP_LOGW(TAG, "CAN send failed (RMI command 0x%02x)", request.data[0]);
    // Preserve the second attempt for named commands even if the first CAN send fails.
    if (!request.repeat || this->rmi_phase_ == RmiPhase::WAITING_REPEAT) {
      this->finish_rmi_(nullptr);
      return;
    }
  }
  if (request.repeat && this->rmi_phase_ == RmiPhase::READY)
    this->rmi_phase_ = RmiPhase::WAITING_REPEAT;
  else if (request.callback)
    this->rmi_phase_ = RmiPhase::WAITING_REPLY;
  else
    this->finish_rmi_(nullptr);
}

void Comfoair::handle_rmi_reply_(const CAN_FRAME &frame) {
  if (this->rmi_phase_ != RmiPhase::WAITING_REPLY)
    return;
  const uint32_t expected = CanAddress(UNIT_NODE, BRIDGE_NODE, 0, false, false, false, this->sequence).canID();
  // Ignore the frame counter and inspect the error bit separately.
  constexpr uint32_t RESPONSE_MASK = 0x1fff4fff;
  if ((frame.id & RESPONSE_MASK) != expected)
    return;

  if (frame.id & 0x8000) {
    ESP_LOGD(TAG, "RMI rejected (command 0x%02x, error 0x%02x)", this->rmi_queue_.front().data[0],
             frame.length ? frame.data.uint8[0] : 0);
    this->finish_rmi_(nullptr);
    return;
  }
  this->finish_rmi_(&frame);
}

void Comfoair::finish_rmi_(const CAN_FRAME *reply) {
  auto callback = std::move(this->rmi_queue_.front().callback);
  this->rmi_queue_.pop_front();
  this->rmi_phase_ = RmiPhase::READY;
  if (callback)
    callback(reply);
}

}  // namespace esphome::comfoair
