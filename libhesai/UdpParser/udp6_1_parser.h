/************************************************************************************************
Copyright (C) 2023 Hesai Technology Co., Ltd.
Copyright (C) 2023 Original Authors
All rights reserved.

All code in this repository is released under the terms of the following Modified BSD License.
Redistribution and use in source and binary forms, with or without modification, are permitted
provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this list of conditions and
  the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice, this list of conditions and
  the following disclaimer in the documentation and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its contributors may be used to endorse or
  promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF
ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
************************************************************************************************/

/*
 * File:       udp6_1_parser.h
 * Description: Declare Udp6_1Parser -- protocol v6.1, the PandarXT family
 *              (PandarXT / XT16 / XT32 / XT32M2X a.k.a. PandarXTM).
 *
 * WHY THIS FILE EXISTS
 * --------------------
 * This fork descends from a JT128-only SDK drop, which ships the v1.4 parser
 * and nothing else: Lidar<T>::Lidar() used to construct Udp1_4Parser
 * unconditionally, and there was no udp_parser.h dispatch at all. The XT32M2X
 * speaks protocol v6.1, so it could not be decoded here.
 *
 * Upstream's Udp6_1Parser derives from GeneralParser and relies on machinery
 * this fork does not have (two-phase decode via ComputeXYZI, frame.packetData,
 * remake_config, lazy point setters). Rather than graft upstream's class
 * hierarchy in -- which would mean touching the JT128 path that the fleet runs
 * -- this parser is standalone and follows the shape of Udp1_4Parser in this
 * fork: single-phase decode straight into frame.points, header includes its
 * own .cc at the bottom.
 *
 * The decode maths is upstream's; the surrounding structure is this fork's.
 * Shared namespace-scope definitions (CorrectionData, the set_ and get_ member
 * checkers, StructType, DistanceCorrectionType) are reused from
 * udp1_4_parser.h rather than redefined, since both headers are pulled into
 * the same translation unit by lidar.h and redefining them would not compile.
 * The per-class helpers (correction/firetime loading, angle tables, frame
 * split, FOV filtering) are duplicated because this fork has no shared base
 * class to hang them on -- if this fork is ever re-vendored onto upstream,
 * this whole file goes away in favour of upstream's GeneralParser version.
 */

#ifndef UDP6_1_PARSER_H_
#define UDP6_1_PARSER_H_

#include "lidar_types.h"
#include <iostream>
#include <iomanip>
#include "udp_protocol_v6_1.h"
// For CorrectionData, DEFINE_SET_GET-generated setters, StructType,
// DistanceCorrectionType and RETURN_MODE_MULTI -- see the note above.
#include "udp1_4_parser.h"

namespace hesai
{
namespace lidar
{

// Triple return (First + Last + Strongest). Reported in the v6.1 tail as the
// return-mode byte; the device's PTC config enum calls the same mode 6.
#define RETURN_MODE_MULTI_TRIPLE (0x3D)

// class Udp6_1Parser
// parses packets and computes points for the PandarXT family
template<typename T_Point>
class Udp6_1Parser {
 public:
  // lidar_type selects the optical-centre offset and whether the XT-S spot
  // correction applies: STR_XTM1 ("XTM1") or STR_XTM2 ("XTM2").
  explicit Udp6_1Parser(const std::string &lidar_type);
  virtual ~Udp6_1Parser();

  int DecodePacket_true(LidarDecodedFrame<T_Point> &frame, const UdpPacket& udpPacket);
  int DecodePacket(LidarDecodedFrame<T_Point> &frame, const UdpPacket& udpPacket);

  void LoadFiretimesFile(const std::string firetimes_path);
  void LoadCorrectionFile(const std::string lidar_correction_file);
  int LoadCorrectionString(const char *correction_string, const int len);
  // get the pointer to the struct of the parsed correction file or firetimes file
  void* getStruct(const int type);

  // set the parsing type
  void SetPcapPlay(int source_type);
  // set frame azimuth
  void SetFrameAzimuth(float frame_start_azimuth);
  void CircleRevise(int &angle);
  void TransformPoint(float& x, float& y, float& z, const TransformParam& transform);
  // determine whether to frame based on azimuth
  bool IsNeedFrameSplit(uint16_t azimuth, FrameDecodeParam &param);
  bool isSetCorrectionSucc() { return get_correction_file_; }
  bool isSetFiretimesSucc() { return get_firetime_file_; }
  int IsChannelFovFilter(int fov, int channel_index, FrameDecodeParam &param);

  // Rebuild the per-beam geometry cache. Cheap; only re-runs when the motor
  // speed or rotation direction changes, since those are the only inputs that
  // are not fixed at correction-load time.
  void RebuildBeamCache(float speed, int rotation_flag);

 private:
  std::string XT_type_;
  // XT-S layering correction, applied for XTM1 only, indexed by 0.5 m distance
  // bin, in units of 0.01 deg (so 3 == 0.03 deg).
  uint32_t spot_correction_angle_[8] = {3, 3, 25, 25, 20, 15, 8, 6};
  int source_type_;
  uint16_t frame_start_azimuth_uint16_;
  LidarOpticalCenter optical_center;
  float firetime_correction_[DEFAULT_MAX_LASER_NUM];
  bool get_firetime_file_;
  CorrectionData correction;
  bool get_correction_file_;
  int32_t last_azimuth_;
  int32_t last_last_azimuth_;

  // ---- exact per-beam geometry (see the note in udp6_1_parser.cc) ----------
  // Instead of quantising every angle onto the 0.01 deg integer grid that this
  // SDK generation uses for its trig LUTs, the fixed part of each beam's
  // direction is precomputed once, in float, and composed with the packet
  // azimuth by angle addition. The packet azimuth is already an exact integer
  // multiple of 0.01 deg, so the result carries no quantisation error at all.
  // chan_* is the azimuth/elevation correction ONLY -- deliberately excluding
  // firetime, because the vendor's optical-centre correction is expressed in
  // that frame. fire_* is the separate firetime rotation. Same split as
  // Udp1_4Parser.
  float chan_sin_el_[DEFAULT_MAX_LASER_NUM];
  float chan_cos_el_[DEFAULT_MAX_LASER_NUM];
  float chan_sin_az_[DEFAULT_MAX_LASER_NUM];
  float chan_cos_az_[DEFAULT_MAX_LASER_NUM];
  float fire_sin_[DEFAULT_MAX_LASER_NUM];
  float fire_cos_[DEFAULT_MAX_LASER_NUM];
  float spot_sin_[8];                          // sin/cos of the XT-S spot correction
  float spot_cos_[8];
  bool beam_cache_valid_;
  float beam_cache_speed_;
  int beam_cache_rot_sign_;
  // synchronization
  bool first_packet_;
  uint64_t last_host_timestamp_;
  uint64_t last_sensor_timestamp_;
  uint8_t packet_count_;
  bool printErrorBool;
  LastUtcTime last_utc_time_;
};
}  // namespace lidar
}  // namespace hesai

#include "udp6_1_parser.cc"

#endif  // UDP6_1_PARSER_H_
