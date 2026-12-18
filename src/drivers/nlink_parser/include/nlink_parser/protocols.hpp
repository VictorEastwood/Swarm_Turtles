#ifndef LINKTRACK_PROTOCOLS_HPP
#define LINKTRACK_PROTOCOLS_HPP

#include "nlink_protocol.h"
#include "nlink_unpack/nlink_linktrack_anchorframe0.h"
#include "nlink_unpack/nlink_linktrack_nodeframe0.h"
#include "nlink_unpack/nlink_linktrack_nodeframe1.h"
#include "nlink_unpack/nlink_linktrack_nodeframe2.h"
#include "nlink_unpack/nlink_linktrack_nodeframe3.h"
#include "nlink_unpack/nlink_linktrack_nodeframe4.h"
#include "nlink_unpack/nlink_linktrack_nodeframe5.h"
#include "nlink_unpack/nlink_linktrack_nodeframe6.h"
#include "nlink_unpack/nlink_linktrack_tagframe0.h"

class NLT_ProtocolAnchorFrame0 : public NLinkProtocol {
public:
  NLT_ProtocolAnchorFrame0()
      : NLinkProtocol(
            true, nlt_anchorframe0_.fixed_part_size,
            {nlt_anchorframe0_.frame_header, nlt_anchorframe0_.function_mark},
            {nlt_anchorframe0_.tail_check}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    nlt_anchorframe0_.UnpackData(data, length());
  }

  bool Verify(const uint8_t *data) override {
    return data[length() - 1] == nlt_anchorframe0_.tail_check;
  }
};

class NLT_ProtocolTagFrame0 : public NLinkProtocol {
public:
  NLT_ProtocolTagFrame0()
      : NLinkProtocol(
            true, g_nlt_tagframe0.fixed_part_size,
            {g_nlt_tagframe0.frame_header, g_nlt_tagframe0.function_mark}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    g_nlt_tagframe0.UnpackData(data, length());
  }
};

class NLT_ProtocolNodeFrame0 : public NLinkProtocolVLength {
public:
  NLT_ProtocolNodeFrame0()
      : NLinkProtocolVLength(
            true, g_nlt_nodeframe0.fixed_part_size,
            {g_nlt_nodeframe0.frame_header, g_nlt_nodeframe0.function_mark}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    g_nlt_nodeframe0.UnpackData(data, length());
  }
};

class NLT_ProtocolNodeFrame1 : public NLinkProtocolVLength {
public:
  NLT_ProtocolNodeFrame1()
      : NLinkProtocolVLength(
            true, g_nlt_nodeframe1.fixed_part_size,
            {g_nlt_nodeframe1.frame_header, g_nlt_nodeframe1.function_mark}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    g_nlt_nodeframe1.UnpackData(data, length());
  }
};

class NLT_ProtocolNodeFrame2 : public NLinkProtocolVLength {
public:
  NLT_ProtocolNodeFrame2()
      : NLinkProtocolVLength(
            true, g_nlt_nodeframe2.fixed_part_size,
            {g_nlt_nodeframe2.frame_header, g_nlt_nodeframe2.function_mark}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    g_nlt_nodeframe2.UnpackData(data, length());
  }
};

class NLT_ProtocolNodeFrame3 : public NLinkProtocolVLength {
public:
  NLT_ProtocolNodeFrame3()
      : NLinkProtocolVLength(
            true, g_nlt_nodeframe3.fixed_part_size,
            {g_nlt_nodeframe3.frame_header, g_nlt_nodeframe3.function_mark}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    g_nlt_nodeframe3.UnpackData(data, length());
  }
};

class NLT_ProtocolNodeFrame4 : public NLinkProtocolVLength {
public:
  NLT_ProtocolNodeFrame4()
      : NLinkProtocolVLength(
            true, g_nlt_nodeframe4.fixed_part_size,
            {g_nlt_nodeframe4.frame_header, g_nlt_nodeframe4.function_mark}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    g_nlt_nodeframe4.UnpackData(data, length());
  }
};

class NLT_ProtocolNodeFrame5 : public NLinkProtocolVLength {
public:
  NLT_ProtocolNodeFrame5()
      : NLinkProtocolVLength(
            true, g_nlt_nodeframe5.fixed_part_size,
            {g_nlt_nodeframe5.frame_header, g_nlt_nodeframe5.function_mark}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    g_nlt_nodeframe5.UnpackData(data, length());
  }
};

class NLT_ProtocolNodeFrame6 : public NLinkProtocolVLength {
public:
  NLT_ProtocolNodeFrame6()
      : NLinkProtocolVLength(
            true, g_nlt_nodeframe6.fixed_part_size,
            {g_nlt_nodeframe6.frame_header, g_nlt_nodeframe6.function_mark}) {}

protected:
  void UnpackFrameData(const uint8_t *data) override {
    g_nlt_nodeframe6.UnpackData(data, length());
  }
};

#endif // LINKTRACK_PROTOCOLS_H