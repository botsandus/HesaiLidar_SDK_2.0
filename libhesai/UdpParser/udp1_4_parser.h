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
 * File:       udp1_4_parser.h
 * Author:     Chang XingShuo <changxingshuo@hesaitech.com>
 * Description: Declare Udp1_4Parser class
*/

#ifndef UDP1_4_PARSER_H_
#define UDP1_4_PARSER_H_
#include "lidar_types.h"
#include <iostream>
#include <iomanip>
#include "udp_protocol_v1_4.h"
namespace hesai
{
namespace lidar
{
#define DEFAULT_MAX_LASER_NUM (128)
#ifndef M_PI
#define M_PI (3.14159265358979323846)
#endif

#define DEFINE_MEMBER_CHECKER(member)                                                                                  \
  template <typename T, typename V = bool>                                                                             \
  struct has_##member : std::false_type                                                                                \
  {                                                                                                                    \
  };                                                                                                                   \
  template <typename T>                                                                                                \
  struct has_##member<                                                                                                 \
      T, typename std::enable_if<!std::is_same<decltype(std::declval<T>().member), void>::value, bool>::type>          \
      : std::true_type                                                                                                 \
  {                                                                                                                    \
  };
#define PANDAR_HAS_MEMBER(C, member) has_##member<C>::value

#define DEFINE_SET_GET(member, Type)                                                                                   \
  template <typename T_Point>                                                                                          \
  inline typename std::enable_if<!PANDAR_HAS_MEMBER(T_Point, member)>::type set_##member(T_Point& point, const Type& value) \
  {                                                                                                                    \
  }                                                                                                                    \
  template <typename T_Point>                                                                                          \
  inline typename std::enable_if<PANDAR_HAS_MEMBER(T_Point, member)>::type set_##member(T_Point& point, const Type& value) \
  {                                                                                                                    \
      point.member = value;                                                                                            \
  }                                                                                                                    \
  template <typename T_Point>                                                                                          \
  inline typename std::enable_if<!PANDAR_HAS_MEMBER(T_Point, member)>::type get_##member(T_Point& point, Type& value)  \
  {                                                                                                                    \
  }                                                                                                                    \
  template <typename T_Point>                                                                                          \
  inline typename std::enable_if<PANDAR_HAS_MEMBER(T_Point, member)>::type get_##member(T_Point& point, Type& value)  \
  {                                                                                                                    \
      value = point.member;                                                                                            \
  }  

DEFINE_MEMBER_CHECKER(x)
DEFINE_MEMBER_CHECKER(y)
DEFINE_MEMBER_CHECKER(z)
DEFINE_MEMBER_CHECKER(intensity)
DEFINE_MEMBER_CHECKER(ring)
DEFINE_MEMBER_CHECKER(timestamp)
DEFINE_MEMBER_CHECKER(weightFactor)
DEFINE_MEMBER_CHECKER(timeSecond)
DEFINE_MEMBER_CHECKER(timeNanosecond)

DEFINE_SET_GET(x, float)  
DEFINE_SET_GET(y, float)  
DEFINE_SET_GET(z, float)  
DEFINE_SET_GET(intensity, uint8_t)  
DEFINE_SET_GET(ring, uint16_t)  
DEFINE_SET_GET(timestamp, double)  
DEFINE_SET_GET(weightFactor, uint8_t)
DEFINE_SET_GET(timeSecond, uint32_t)
DEFINE_SET_GET(timeNanosecond, uint32_t)


enum StructType {
  CORRECTION_STRUCT = 1,
  FIRETIME_STRUCT = 2
};

enum DistanceCorrectionType {
  OpticalCenter,
  GeometricCenter,
};

struct CorrectionData {
  double elevation[DEFAULT_MAX_LASER_NUM];
  double azimuth[DEFAULT_MAX_LASER_NUM];
  int int_elevation[DEFAULT_MAX_LASER_NUM];
  int int_azimuth[DEFAULT_MAX_LASER_NUM];
  bool display[DEFAULT_MAX_LASER_NUM];
  std::string hash;
  CorrectionData() {
    memset(elevation, 0, sizeof(double) * DEFAULT_MAX_LASER_NUM);
    memset(azimuth, 0, sizeof(double) * DEFAULT_MAX_LASER_NUM);
    for (int i = 0; i < DEFAULT_MAX_LASER_NUM; ++i) {  
        display[i] = true;
    } 
    hash = "";
  }
};

#define RETURN_MODE_MULTI (0x39)
// class Udp1_4Parser
// parsers packets and computes points for JT128
template<typename T_Point>
class Udp1_4Parser {
 public:
  Udp1_4Parser();
  virtual ~Udp1_4Parser();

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
  // Rebuild the per-beam geometry cache; only re-runs when the motor speed or
  // rotation direction changes. See the note on the cache members below.
  void RebuildBeamCache(float speed, int rotation_flag);
  void CircleRevise(int &angle);
  void TransformPoint(float& x, float& y, float& z, const TransformParam& transform);
  // crc
  void CRCInit();
  uint32_t CRCCalc(const uint8_t *bytes, int len, int zeros_num);
  // compute optical center correction
  // NOTE: superseded in the decode path by the exact per-beam geometry below,
  // which does the same correction without rounding onto the 0.01 deg grid.
  // Kept for API compatibility; no longer called when decoding.
  void GetDistanceCorrection(LidarOpticalCenter optical_center, int &azimuth, int &elevation, float &distance, DistanceCorrectionType type);
  // determine whether to frame based on azimuth
  bool IsNeedFrameSplit(uint16_t azimuth, FrameDecodeParam &param);
  bool isSetCorrectionSucc() { return get_correction_file_; }
  bool isSetFiretimesSucc() { return get_firetime_file_; }
  int IsChannelFovFilter(int fov, int channel_index, FrameDecodeParam &param);

  
 private:
  int source_type_;
  uint16_t frame_start_azimuth_uint16_;
  LidarOpticalCenter optical_center;
  float firetime_correction_[DEFAULT_MAX_LASER_NUM];
  bool get_firetime_file_;
  CorrectionData correction;
  bool get_correction_file_;
  int32_t last_azimuth_;
  int32_t last_last_azimuth_;
  float cos_all_angle_[CIRCLE];
  float sin_all_angle_[CIRCLE];

  // ---- exact per-beam geometry -------------------------------------------
  // This SDK generation quantises every angle onto a 0.01 deg integer grid
  // (kFineResolutionInt == 1) before looking up cos_all_angle_/sin_all_angle_.
  // The packet azimuth is already an exact integer count of 0.01 deg, so the
  // only quantisation actually being inflicted is on the per-channel
  // corrections. Those are fixed once the correction file (and, for firetime,
  // the motor speed) is known, so precompute their sin/cos exactly and compose
  // with the column azimuth by angle addition instead. Costs ~1 KB and is
  // cheaper than the table lookups it replaces.
  //
  // chan_* is the azimuth/elevation correction ONLY -- deliberately excluding
  // firetime, because the vendor's optical-centre correction is expressed in
  // that frame. fire_* is the separate firetime rotation.
  float chan_sin_el_[DEFAULT_MAX_LASER_NUM];
  float chan_cos_el_[DEFAULT_MAX_LASER_NUM];
  float chan_sin_az_[DEFAULT_MAX_LASER_NUM];
  float chan_cos_az_[DEFAULT_MAX_LASER_NUM];
  float chan_dir_x_[DEFAULT_MAX_LASER_NUM];   // cos(el) * sin(az)
  float chan_dir_y_[DEFAULT_MAX_LASER_NUM];   // cos(el) * cos(az)
  float fire_sin_[DEFAULT_MAX_LASER_NUM];
  float fire_cos_[DEFAULT_MAX_LASER_NUM];
  bool beam_cache_valid_;
  // What is held of a scan for an OrganizedCloudTarget until the scan ends (see
  // DecodeOrganizedScan). held_cols_ columns, the first held_cols_ of the scan.
  static constexpr uint32_t kMaxHeldFire = 64;
  bool held_active_ = false;            // the columns of this scan are still being held
  uint32_t held_rows_ = 0;              // lasers per column
  uint32_t held_cap_ = 0;               // columns there is room for
  uint32_t held_cols_ = 0;
  std::vector<uint32_t> held_units_;    // rows x cap, row after row: range (16 bits, 0 once
                                        // gated as noise) | reflectivity << 16
  std::vector<float> held_sin_, held_cos_, held_dist_unit_;   // per column
  std::vector<double> held_time_;       // per column: time of its packet, s
  // The firetime rotation changes with the motor speed within a scan: entry k
  // (sin of each laser, then cos) is the one of the columns from held_fire_col_[k].
  std::vector<float> held_fire_;
  uint32_t held_fire_col_[kMaxHeldFire + 1];
  uint32_t held_fire_count_ = 0;
  uint64_t held_fire_generation_ = 0;
  uint64_t beam_cache_generation_ = 0;  // counts RebuildBeamCache
  // Scratch of the row being decoded.
  std::vector<float> row_dist_, row_fire_sin_, row_fire_cos_, row_x_, row_y_, row_z_;
  std::vector<uint32_t> row_t_ns_;
  std::vector<uint8_t> row_points_;
  void BeginOrganizedScan(OrganizedCloudTarget& target, uint32_t laser_num);
  void DecodeOrganizedScan(LidarDecodedFrame<T_Point>& frame);
  float beam_cache_speed_;
  int beam_cache_rot_sign_;
  // synchronization
  bool first_packet_;
  uint64_t last_host_timestamp_;
  uint64_t last_sensor_timestamp_;
  uint8_t packet_count_;
  bool printErrorBool;
  uint32_t m_CRCTable[256];
  bool crc_initialized;
  LastUtcTime last_utc_time_;
};
}  // namespace lidar
}  // namespace hesai

#include "udp1_4_parser.cc"

#endif  // UDP1_4_PARSER_H_
