#include "nlink_protocol.h"

#include <assert.h>
#include <cstdint>
#include <numeric>
#include <string>

void NLinkProtocol::HandleData(const uint8_t *data) {
  UnpackFrameData(data);
  assert(HandleDataCallback_);
  HandleDataCallback_();
}

bool NLinkProtocol::Verify(const uint8_t *data) {
  uint8_t sum = 0;
  // 修复：添加显式类型转换，避免符号比较警告
  size_t data_length = length();
  if (data_length < sizeof(sum)) {
    return false; // 数据长度不足以包含校验和
  }
  return data[data_length - 1] ==
         std::accumulate(data, data + data_length - sizeof(sum), sum);
}

bool NLinkProtocolVLength::UpdateLength(const uint8_t *data,
                                        size_t available_bytes) {
  if (available_bytes < 4)
    return false;
  // 修复：确保类型安全
  uint16_t length_value = static_cast<uint16_t>(data[2]) | (static_cast<uint16_t>(data[3]) << 8);
  return set_length(static_cast<size_t>(length_value));
}