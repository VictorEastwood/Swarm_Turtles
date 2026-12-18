#include "nprotocol_extracter.h"

#include <algorithm>
#include <cassert>
#include <iostream>

void NProtocolExtracter::AddProtocol(NProtocolBase *protocol) {
  assert(std::find(protocols_.begin(), protocols_.end(), protocol) ==
         protocols_.end());
  protocols_.push_back(protocol);
  if (protocol->fixed_header().size() > static_cast<size_t>(max_header_size_)) {
    max_header_size_ = static_cast<int>(protocol->fixed_header().size());
  }
}

void NProtocolExtracter::RemoveProtocol(NProtocolBase *protocol) {
  auto index = std::find(protocols_.begin(), protocols_.end(), protocol);
  assert(index != protocols_.end());
  protocols_.erase(index);

  size_t max_size = 0;
  for (auto p : protocols_) {
    if (p->fixed_header().size() > max_size) {
      max_size = p->fixed_header().size();
    }
  }
  max_header_size_ = static_cast<int>(max_size);
}

void NProtocolExtracter::AddNewData(const uint8_t *data, size_t data_length) {
  AddNewData(std::string(reinterpret_cast<const char *>(data), data_length));
}

struct SortInfo {
  NProtocolBase *protocol;
  size_t header_index;
};

void NProtocolExtracter::AddNewData(const std::string &data) {
  if (data.empty())
    return;

  auto data_array = prev_data_array_ + data;
  prev_data_array_.clear();

  size_t incomplete_index = data_array.size();

  std::vector<SortInfo> sort_infos;
  for (size_t i = 0; i < protocols_.size(); ++i) {
    auto protocol = protocols_.at(i);

    const auto &fixed_header = protocol->fixed_header();

    auto header_index = -fixed_header.size();
    for (;;) {
      header_index =
          data_array.find(fixed_header, header_index + fixed_header.size());
      if (header_index != std::string::npos) {
        sort_infos.push_back(SortInfo{protocol, header_index});
      } else
        break;
    }
  }

  std::sort(sort_infos.begin(), sort_infos.end(), [](SortInfo a, SortInfo b) {
    if (a.header_index < b.header_index)
      return true;
    else if (a.header_index == b.header_index) {
      if (a.protocol->length() < b.protocol->length()) {
        return true;
      }
    }
    return false;
  });

  size_t index_begin = 0;

  for (const auto &sort_info : sort_infos) {
    auto header_index = sort_info.header_index;
    if (header_index < index_begin)
      continue;
    auto protocol = sort_info.protocol;
    auto data_begin =
        reinterpret_cast<const uint8_t *>(data_array.data()) + header_index;
    auto available_bytes = data_array.size() - header_index;
    if (protocol->is_length_knowable()) {
      if (!protocol->UpdateLength(data_begin, available_bytes)) {
        if (incomplete_index == data_array.size()) {
          incomplete_index = header_index;
        }
        continue;
      }
      if (available_bytes < protocol->length()) {
        if (incomplete_index == data_array.size()) {
          incomplete_index = header_index;
        }
        continue;
      }
    } else {
      auto fixed_header = protocol->fixed_header();
      auto fixed_tail = protocol->fixed_tail();
      auto tail_index =
          data_array.find(fixed_tail, header_index + fixed_header.size());
      if (tail_index == std::string::npos) {
        if (incomplete_index == data_array.size()) {
          incomplete_index = header_index;
        }
        continue;
      }
      protocol->set_length(tail_index - header_index + fixed_tail.size());
    }

    if (!protocol->Verify(data_begin)) {
      continue;
    }
    protocol->HandleData(data_begin);

    incomplete_index = data_array.size();

    index_begin = header_index + protocol->length();
  }

  if (incomplete_index + static_cast<size_t>(max_header_size_) - 1 <= data_array.size()) {
    prev_data_array_ = data_array.substr(incomplete_index);
  } else {
    if (index_begin + static_cast<size_t>(max_header_size_) - 1 <= data_array.size()) {
      prev_data_array_ =
          data_array.substr(data_array.size() + 1 - max_header_size_);
    } else {
      prev_data_array_ = data_array.substr(index_begin);
    }
  }
}