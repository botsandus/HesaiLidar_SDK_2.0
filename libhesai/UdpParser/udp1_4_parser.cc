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
 * File:       udp1_4_parser.cc
 * Author:     Chang XingShuo <changxingshuo@hesaitech.com>
 * Description: Implemente Udp1_4Parser class
*/
#ifndef UDP1_4_PARSER_CC_
#define UDP1_4_PARSER_CC_
#include "udp1_4_parser.h"
#include <limits>
#if defined(__x86_64__) && defined(__GNUC__)
#include <immintrin.h>
#endif
using namespace hesai::lidar;

template<typename T_Point>
Udp1_4Parser<T_Point>::Udp1_4Parser() {
  optical_center.setNoFlag(LidarOpticalCenter{-0.0076, 0.01367, 0.01274});
  LogInfo("init JT128 parser");
  last_host_timestamp_ = 0;
  last_sensor_timestamp_ = 0;
  packet_count_ = 0;
  source_type_ = -1;
  first_packet_ = true;
  printErrorBool = true;
  frame_start_azimuth_uint16_ = 0;
  last_azimuth_ = 0;
  last_last_azimuth_ = 0;
  crc_initialized = false;
  get_correction_file_ = false;
  beam_cache_valid_ = false;
  beam_cache_speed_ = 0.f;
  beam_cache_rot_sign_ = 0;
  for (int j = 0; j < DEFAULT_MAX_LASER_NUM; ++j) {
    chan_sin_el_[j] = 0.f; chan_cos_el_[j] = 1.f;
    chan_sin_az_[j] = 0.f; chan_cos_az_[j] = 1.f;
    fire_sin_[j] = 0.f; fire_cos_[j] = 1.f;
  }
  for (int i = 0; i < CIRCLE; ++i) {
    sin_all_angle_[i] = std::sin(i * 2 * M_PI / CIRCLE);
    cos_all_angle_[i] = std::cos(i * 2 * M_PI / CIRCLE);
  }
}

// Precompute the fixed part of every beam's direction, exactly. Constant for a
// given correction file + motor speed, so this runs once at startup and again
// only when the speed or rotation direction changes -- never per point.
// x, y, z of one laser over the columns of a scan, from its ranges.
//
// The maths of the per-packet decode (see DecodePacket_true), laid the other way
// round: the beam is the same along a row, the column azimuth and the firetime
// rotation change. There is no branch on the data, a no-return or an uncorrected
// range is a select, and the same single-precision operations are done in the
// same order whatever the width, so the 1, 4 and 8 column versions give the bits
// of the per-packet decode.
namespace jt128_decode {

struct RowConstants {
  float dir_x, dir_y, sin_el;   // of the laser: cos(el)*sin(az), cos(el)*cos(az), sin(el)
  float oc_x, oc_y, oc_z;       // optical centre
  bool correct_distance;
  bool use_firetime;
  const float* fire_sin;        // per column
  const float* fire_cos;
  const float* sin_col;
  const float* cos_col;
};

typedef void (*RowXyzFn)(const float* dist, int n, const RowConstants& c,
                         float* x, float* y, float* z);

inline void RowXyzScalar(const float* dist, int n, const RowConstants& c,
                         float* x, float* y, float* z) {
  const float kNaN = std::numeric_limits<float>::quiet_NaN();
  for (int i = 0; i < n; i++) {
    const float distance = dist[i];
    float hx = distance * c.dir_x;
    float hy = distance * c.dir_y;
    float hz = distance * c.sin_el;
    const float px = hx + c.oc_x;
    const float py = hy + c.oc_y;
    const float pz = hz + c.oc_z;
    const float dg2 = px * px + py * py + pz * pz;
    const bool corrected = c.correct_distance && distance > 0.09f && dg2 > 1e-12f;
    if (corrected) { hx = px; hy = py; hz = pz; }
    const bool valid = corrected ? !(dg2 < 1e-6f) : !(distance < 0.001f);
    if (c.use_firetime) {
      const float fs = c.fire_sin[i], fc = c.fire_cos[i];
      const float rx = hx * fc + hy * fs;
      const float ry = hy * fc - hx * fs;
      hx = rx; hy = ry;
    }
    x[i] = valid ? c.sin_col[i] * hy + c.cos_col[i] * hx : kNaN;
    y[i] = valid ? c.cos_col[i] * hy - c.sin_col[i] * hx : kNaN;
    z[i] = valid ? hz : kNaN;
  }
}

#if defined(__x86_64__) && defined(__GNUC__)
// The same, 4 columns (SSE2, part of every x86-64) or 8 columns (AVX2, picked at
// run time) at a time. Neither enables FMA: a fused multiply-add would round
// differently from the scalar code.
#define HESAI_JT128_SELECT(P, mask, a, b) P##or_ps(P##and_ps(mask, a), P##andnot_ps(mask, b))
#define HESAI_JT128_CMP__mm_(a, b, sse, avx) sse(a, b)
#define HESAI_JT128_CMP__mm256_(a, b, sse, avx) _mm256_cmp_ps(a, b, avx)
#define HESAI_JT128_GT(P, a, b) HESAI_JT128_CMP_##P(a, b, _mm_cmpgt_ps, _CMP_GT_OQ)
#define HESAI_JT128_NLT(P, a, b) HESAI_JT128_CMP_##P(a, b, _mm_cmpnlt_ps, _CMP_NLT_UQ)
#define HESAI_JT128_ALL_ONES(P) HESAI_JT128_GT(P, P##set1_ps(1.f), P##setzero_ps())
#define HESAI_JT128_ROW_XYZ(NAME, TARGET, W, V, P)                                               \
  __attribute__((target(TARGET)))                                                                 \
  inline void NAME(const float* dist, int n, const RowConstants& c,                               \
                   float* x, float* y, float* z) {                                                \
    const V dir_x = P##set1_ps(c.dir_x), dir_y = P##set1_ps(c.dir_y);                             \
    const V sin_el = P##set1_ps(c.sin_el);                                                        \
    const V oc_x = P##set1_ps(c.oc_x), oc_y = P##set1_ps(c.oc_y), oc_z = P##set1_ps(c.oc_z);      \
    const V nan = P##set1_ps(std::numeric_limits<float>::quiet_NaN());                            \
    const V correct = c.correct_distance ? HESAI_JT128_ALL_ONES(P) : P##setzero_ps();             \
    int i = 0;                                                                                    \
    for (; i + W <= n; i += W) {                                                                  \
      const V d = P##loadu_ps(dist + i);                                                          \
      V hx = P##mul_ps(d, dir_x);                                                                 \
      V hy = P##mul_ps(d, dir_y);                                                                 \
      V hz = P##mul_ps(d, sin_el);                                                                \
      const V px = P##add_ps(hx, oc_x), py = P##add_ps(hy, oc_y), pz = P##add_ps(hz, oc_z);       \
      const V dg2 = P##add_ps(P##add_ps(P##mul_ps(px, px), P##mul_ps(py, py)), P##mul_ps(pz, pz)); \
      const V corrected = P##and_ps(correct, P##and_ps(                                           \
        HESAI_JT128_GT(P, d, P##set1_ps(0.09f)), HESAI_JT128_GT(P, dg2, P##set1_ps(1e-12f))));    \
      hx = HESAI_JT128_SELECT(P, corrected, px, hx);                                              \
      hy = HESAI_JT128_SELECT(P, corrected, py, hy);                                              \
      hz = HESAI_JT128_SELECT(P, corrected, pz, hz);                                              \
      const V valid = HESAI_JT128_SELECT(P, corrected,                                            \
        HESAI_JT128_NLT(P, dg2, P##set1_ps(1e-6f)), HESAI_JT128_NLT(P, d, P##set1_ps(0.001f)));   \
      if (c.use_firetime) {                                                                       \
        const V fs = P##loadu_ps(c.fire_sin + i), fc = P##loadu_ps(c.fire_cos + i);               \
        const V rx = P##add_ps(P##mul_ps(hx, fc), P##mul_ps(hy, fs));                             \
        const V ry = P##sub_ps(P##mul_ps(hy, fc), P##mul_ps(hx, fs));                             \
        hx = rx; hy = ry;                                                                         \
      }                                                                                           \
      const V sin_col = P##loadu_ps(c.sin_col + i), cos_col = P##loadu_ps(c.cos_col + i);         \
      const V vx = P##add_ps(P##mul_ps(sin_col, hy), P##mul_ps(cos_col, hx));                     \
      const V vy = P##sub_ps(P##mul_ps(cos_col, hy), P##mul_ps(sin_col, hx));                     \
      P##storeu_ps(x + i, HESAI_JT128_SELECT(P, valid, vx, nan));                                 \
      P##storeu_ps(y + i, HESAI_JT128_SELECT(P, valid, vy, nan));                                 \
      P##storeu_ps(z + i, HESAI_JT128_SELECT(P, valid, hz, nan));                                 \
    }                                                                                             \
    if (i < n) {                                                                                  \
      RowConstants rest = c;                                                                      \
      rest.fire_sin += i; rest.fire_cos += i; rest.sin_col += i; rest.cos_col += i;               \
      RowXyzScalar(dist + i, n - i, rest, x + i, y + i, z + i);                                   \
    }                                                                                             \
  }
HESAI_JT128_ROW_XYZ(RowXyzSse2, "sse2", 4, __m128, _mm_)
HESAI_JT128_ROW_XYZ(RowXyzAvx2, "avx2", 8, __m256, _mm256_)
#undef HESAI_JT128_ROW_XYZ
#undef HESAI_JT128_ALL_ONES
#undef HESAI_JT128_NLT
#undef HESAI_JT128_GT
#undef HESAI_JT128_CMP__mm256_
#undef HESAI_JT128_CMP__mm_
#undef HESAI_JT128_SELECT

inline RowXyzFn PickRowXyz() {
  return __builtin_cpu_supports("avx2") ? RowXyzAvx2 : RowXyzSse2;
}
#else
inline RowXyzFn PickRowXyz() { return RowXyzScalar; }
#endif

}  // namespace jt128_decode

// Start of a scan: takes the organised cloud to fill, if there is one that suits.
template<typename T_Point>
void Udp1_4Parser<T_Point>::BeginOrganizedScan(OrganizedCloudTarget& target, uint32_t laser_num) {
  held_cols_ = 0;
  held_fire_count_ = 0;
  target.cols_written = 0;
  held_active_ = target.cloud != nullptr && target.cols > 0 && target.rows == laser_num;
  if (!held_active_ || (held_rows_ == target.rows && held_cap_ == target.cols)) return;
  held_rows_ = target.rows;
  held_cap_ = target.cols;
  held_units_.resize(static_cast<size_t>(held_rows_) * held_cap_);
  held_fire_.resize(static_cast<size_t>(kMaxHeldFire) * 2 * held_rows_);
  for (auto* v : {&held_sin_, &held_cos_, &held_dist_unit_, &row_dist_, &row_fire_sin_,
                  &row_fire_cos_, &row_x_, &row_y_, &row_z_}) {
    v->resize(held_cap_);
  }
  held_time_.resize(held_cap_);
  row_t_ns_.resize(held_cap_);
  row_points_.resize(static_cast<size_t>(held_cap_) * OrganizedCloudTarget::kPointStep);
}

// End of a scan: decodes the held columns into the organised cloud.
//
// The cloud is 2.5 MB for a JT128 and its rows are 20 kB apart, so a column
// written when its packet comes in lands one point per page of a buffer that is
// not in the cache, and the buffer has to exist, zeroed, for the 100 ms of the
// scan. What is held instead is the 4 bytes of each return, already laid row
// after row (460 kB, which stays in the cache). The cloud is then built in one
// go, one laser at a time over all the columns, appended front to back, and is
// still warm when its subscriber reads it.
//
// The beam geometry and the optical centre are read here: a correction or
// firetime file that changes during a scan (start-up) applies to the whole of
// that scan, where the per-packet decode applies it from the next packet.
template<typename T_Point>
void Udp1_4Parser<T_Point>::DecodeOrganizedScan(LidarDecodedFrame<T_Point>& frame) {
  static const jt128_decode::RowXyzFn row_xyz = jt128_decode::PickRowXyz();
  OrganizedCloudTarget& target = frame.organized;
  const uint32_t n = held_cols_;
  held_cols_ = 0;
  held_active_ = false;
  if (n == 0 || target.cloud == nullptr) return;

  // t of each column, as the ROS driver works it out from the point timestamps.
  const double scan_start_s = held_time_[0] + target.time_offset;
  for (uint32_t col = 0; col < n; col++) {
    if (col > 0 && held_time_[col] == held_time_[col - 1]) {
      row_t_ns_[col] = row_t_ns_[col - 1];
      continue;
    }
    const double offset_s = (held_time_[col] + target.time_offset) - scan_start_s;
    row_t_ns_[col] = (offset_s > 0.0) ? static_cast<uint32_t>(offset_s * 1e9) : 0u;
  }

  jt128_decode::RowConstants c;
  c.oc_x = optical_center.x; c.oc_y = optical_center.y; c.oc_z = optical_center.z;
  c.correct_distance = get_correction_file_ && frame.fParam.distance_correction_flag;
  c.use_firetime = get_firetime_file_ && held_fire_count_ > 0;
  c.fire_sin = row_fire_sin_.data();
  c.fire_cos = row_fire_cos_.data();
  c.sin_col = held_sin_.data();
  c.cos_col = held_cos_.data();
  held_fire_col_[held_fire_count_] = n;

  const size_t row_bytes = static_cast<size_t>(n) * OrganizedCloudTarget::kPointStep;
  target.cloud->clear();
  target.cloud->reserve(row_bytes * held_rows_);
  for (uint32_t j = 0; j < held_rows_; j++) {
    const uint32_t* units = held_units_.data() + static_cast<size_t>(j) * held_cap_;
    float* dist = row_dist_.data();
    for (uint32_t col = 0; col < n; col++) {
      dist[col] = static_cast<float>(static_cast<int>(units[col] & 0xFFFFu)) * held_dist_unit_[col];
    }
    if (c.use_firetime) {
      for (uint32_t k = 0; k < held_fire_count_; k++) {
        const float* fire = held_fire_.data() + static_cast<size_t>(k) * 2 * held_rows_;
        const uint32_t end = std::min(held_fire_col_[k + 1], n);
        std::fill(row_fire_sin_.begin() + held_fire_col_[k], row_fire_sin_.begin() + end, fire[j]);
        std::fill(row_fire_cos_.begin() + held_fire_col_[k], row_fire_cos_.begin() + end, fire[held_rows_ + j]);
      }
    }
    c.dir_x = chan_dir_x_[j];
    c.dir_y = chan_dir_y_[j];
    c.sin_el = chan_sin_el_[j];
    row_xyz(dist, static_cast<int>(n), c, row_x_.data(), row_y_.data(), row_z_.data());

    uint8_t* out = row_points_.data();
    const float* x = row_x_.data();
    const float* y = row_y_.data();
    const float* z = row_z_.data();
    const uint32_t* t_ns = row_t_ns_.data();
    const uint16_t ring = static_cast<uint16_t>(j);
    for (uint32_t col = 0; col < n; col++, out += OrganizedCloudTarget::kPointStep) {
      const float intensity = static_cast<float>((units[col] >> 16) & 0xFFu);
      memcpy(out, &x[col], 4);
      memcpy(out + 4, &y[col], 4);
      memcpy(out + 8, &z[col], 4);
      memcpy(out + 12, &intensity, 4);
      memcpy(out + 16, &ring, 2);
      memcpy(out + 18, &t_ns[col], 4);
    }
    target.cloud->insert(target.cloud->end(), row_points_.data(), row_points_.data() + row_bytes);
  }
  target.cols_written = n;
}

template<typename T_Point>
void Udp1_4Parser<T_Point>::RebuildBeamCache(float speed, int rotation_flag) {
  const double kDeg2Rad = M_PI / 180.0;
  const int sign = (rotation_flag > 0) ? 1 : -1;
  // The beams' own directions only change with the correction and firetime
  // files (which clear beam_cache_valid_). The firetime rotation also follows
  // the motor speed, which the lidar reports a little differently several times
  // a scan: that part alone is redone then.
  if (!beam_cache_valid_) {
    for (int j = 0; j < DEFAULT_MAX_LASER_NUM; ++j) {
      const double el = correction.elevation[j] * kDeg2Rad;
      const double az = correction.azimuth[j] * kDeg2Rad;
      chan_sin_el_[j] = static_cast<float>(std::sin(el));
      chan_cos_el_[j] = static_cast<float>(std::cos(el));
      chan_sin_az_[j] = static_cast<float>(std::sin(az));
      chan_cos_az_[j] = static_cast<float>(std::cos(az));
      // Horizontal part of the unit direction, as the float products the decoder
      // used to form for every point.
      chan_dir_x_[j] = chan_cos_el_[j] * chan_sin_az_[j];
      chan_dir_y_[j] = chan_cos_el_[j] * chan_cos_az_[j];
    }
  }
  for (int j = 0; j < DEFAULT_MAX_LASER_NUM; ++j) {
    // firetime_correction_ is pre-scaled at load time by 6E-6 *
    // kAllFineResolutionInt, i.e. it is already in units of 0.01 deg per RPM.
    const double fire_deg = sign * firetime_correction_[j] * speed / kAllFineResolutionFloat;
    fire_sin_[j] = static_cast<float>(std::sin(fire_deg * kDeg2Rad));
    fire_cos_[j] = static_cast<float>(std::cos(fire_deg * kDeg2Rad));
  }
  beam_cache_valid_ = true;
  beam_cache_generation_++;
  beam_cache_speed_ = speed;
  beam_cache_rot_sign_ = sign;
}

template<typename T_Point>
Udp1_4Parser<T_Point>::~Udp1_4Parser() { LogInfo("release JT128 parser"); }

template <typename T_Point>
void Udp1_4Parser<T_Point>::LoadCorrectionFile(const std::string lidar_correction_file) {
  std::ifstream fin(lidar_correction_file, std::ios::in);
  if (fin.is_open()) {
    int length = 0;
    fin.seekg(0, std::ios::end);
    length = static_cast<int>(fin.tellg());
    fin.seekg(0, std::ios::beg);
    char *buffer = new char[length];
    fin.read(buffer, length);
    fin.close();
    int ret = LoadCorrectionString(buffer, length);
    delete[] buffer;
    if (ret != 0) {
      LogError("Parse local correction file Error");
    } else {
      LogInfo("Parser correction file success!");
    }
  } else {
    LogError("Open correction file failed");
    return;
  }
}

template <typename T_Point>
int Udp1_4Parser<T_Point>::LoadCorrectionString(const char *correction_content, const int len) {
  try {
    std::string correction_content_str = correction_content;
    std::istringstream ifs(correction_content_str);
    std::string line;
    std::string hash = "";
    int is_hav_eeff = 0;
    // skip first line "Laser id,Elevation,Azimuth" or "eeff"
    std::getline(ifs, line);  
    float elevation_list[DEFAULT_MAX_LASER_NUM], azimuth_list[DEFAULT_MAX_LASER_NUM];
    std::vector<std::string> vfirstLine;
    split_string(vfirstLine, line, ',');
    if (vfirstLine[0] == "EEFF" || vfirstLine[0] == "eeff") {
      // skip second line
      std::getline(ifs, line);  
      is_hav_eeff = 1;
    }

    int lineCount = 0;
    while (std::getline(ifs, line)) {
      std::vector<std::string> vLineSplit;
      split_string(vLineSplit, line, ',');
      // skip error line or hash value line

      if (vLineSplit.size() > 0 && vLineSplit[0].size() == 64) {
        hash = vLineSplit[0];
        SHA256_USE sha256;
        // 按行读取内容  
        int readCount = lineCount + 1 + is_hav_eeff;
        int i = 0;
        for (i = 0; i < len; i++) {
          if (correction_content[i] == '\n') {
            readCount--;
          }
          if (readCount <= 0) break;
        }
        sha256.update(correction_content, i + 1);
        uint8_t u8Hash[32];
        sha256.hexdigest(u8Hash);
        std::ostringstream oss;  
        for (size_t i = 0; i < sizeof(u8Hash); ++i) {  
            oss << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(u8Hash[i]);  
        }  
        std::string hashString = oss.str(); 
        if (hashString != hash) {
          LogWarning("correction file is invalid, hash is error, lineCount: %d", lineCount);
        }
        continue;
      }
      if (vLineSplit.size() != 3) {  
        continue;
      } else {
        lineCount++;
        if (lineCount > DEFAULT_MAX_LASER_NUM) {
          throw std::invalid_argument("invalid correction input file!(count)");
        }
      }
      float elevation, azimuth;
      int laserId = 0;
      laserId = std::stoi(vLineSplit[0]);
      elevation = std::stof(vLineSplit[1]);
      azimuth = std::stof(vLineSplit[2]);

      if (laserId > DEFAULT_MAX_LASER_NUM || laserId <= 0) {
        throw std::invalid_argument("laser id is wrong in correction file. laser Id: "   
                                      + std::to_string(laserId) + ", line: " + std::to_string(lineCount));
      }
      if (laserId != lineCount) {
        LogWarning("laser id is wrong in correction file. laser Id: %d, line: %d.  continue", laserId, lineCount);
        lineCount--;
        continue;
      }
      elevation_list[laserId - 1] = elevation;
      azimuth_list[laserId - 1] = azimuth;
    }

    for (int i = 0; i < lineCount; ++i) {
      this->correction.elevation[i] = elevation_list[i];
      this->correction.azimuth[i] = azimuth_list[i];
      correction.int_azimuth[i] = doubleToInt(correction.azimuth[i] * kAllFineResolutionFloat);
      correction.int_elevation[i] = doubleToInt(correction.elevation[i] * kAllFineResolutionFloat);
    }
    this->correction.hash = hash;
    this->get_correction_file_ = true;
    beam_cache_valid_ = false;   // corrections changed -> per-beam geometry is stale
  } catch (const std::exception &e) {
    LogFatal("load correction error: %s", e.what());
    this->get_correction_file_ = false;
    return -1;
  }
  return 0;
}

template <typename T_Point>
void Udp1_4Parser<T_Point>::LoadFiretimesFile(const std::string firetimes_path) {
  try {
    std::ifstream inFile(firetimes_path, std::ios::in);
    if (inFile.is_open()) {
      std::string lineStr;

      //skip first line
      std::getline(inFile, lineStr); 
      int lineCount = 0;
      while (getline(inFile, lineStr)) {
        std::vector<std::string> vLineSplit;
        split_string(vLineSplit, lineStr, ',');
        // skip error line or hash value line
        if (vLineSplit.size() < 2) {  
          continue;
        } else {
          lineCount++;
        }
        float deltTime = 0.f;
        int laserId = 0;
        laserId = std::stoi(vLineSplit[0]);
        deltTime = std::stof(vLineSplit[1]);
        if (laserId > DEFAULT_MAX_LASER_NUM || laserId <= 0) {
          throw std::invalid_argument("laser id is wrong in firetimes file. laser Id: "   
                                      + std::to_string(laserId) + ", line: " + std::to_string(lineCount));
        }
        firetime_correction_[laserId - 1] = deltTime * 6E-6 * kAllFineResolutionInt;
      }
    } else {
      throw std::invalid_argument("Open firetime file failed");
    }
    this->get_firetime_file_ = true;
    beam_cache_valid_ = false;   // firetimes changed -> per-beam geometry is stale
    LogInfo("Open firetime file success!");
  } catch (const std::exception &e) {
    LogError("load firetimes error: %s", e.what());
    this->get_firetime_file_ = false;
  }
  return;
}

template <typename T_Point>
void* Udp1_4Parser<T_Point>::getStruct(const int type) {
  if (type == CORRECTION_STRUCT)
    return (void*)&(correction);
  else if (type == FIRETIME_STRUCT)
    return (void*)&firetime_correction_;
  return nullptr;
}

template<typename T_Point>
int Udp1_4Parser<T_Point>::DecodePacket_true(LidarDecodedFrame<T_Point> &frame, const UdpPacket& udpPacket) 
{
  if (udpPacket.buffer[0] != 0xEE || udpPacket.buffer[1] != 0xFF ||
      udpPacket.buffer[2] != 1 || udpPacket.buffer[3] != 4) {
    LogDebug("Invalid point cloud");
    return -1;
  }
  const HS_LIDAR_HEADER_ME_V4 *pHeader =
      reinterpret_cast<const HS_LIDAR_HEADER_ME_V4 *>(
          udpPacket.buffer + sizeof(HS_LIDAR_PRE_HEADER));
  int unitSize = pHeader->unitSize();

  const auto *pTail = reinterpret_cast<const HS_LIDAR_TAIL_ME_V4 *>(
      (const unsigned char *)pHeader + sizeof(HS_LIDAR_HEADER_ME_V4) +
      (sizeof(HS_LIDAR_BODY_AZIMUTH_ME_V4) + unitSize * pHeader->GetLaserNum()) *
      pHeader->GetBlockNum() + sizeof(HS_LIDAR_BODY_CRC_ME_V4) +
      (hasFunctionSafety(pHeader->m_u8Status) ? sizeof(HS_LIDAR_FUNC_SAFETY_ME_V4) : 0));
  // if (hasSeqNum(pHeader->m_u8Status)) {
  //   const HS_LIDAR_TAIL_SEQ_NUM_ME_V4 *pTailSeqNum =
  //       reinterpret_cast<const HS_LIDAR_TAIL_SEQ_NUM_ME_V4 *>(
  //           (const unsigned char *)pHeader + sizeof(HS_LIDAR_HEADER_ME_V4) +
  //           (sizeof(HS_LIDAR_BODY_AZIMUTH_ME_V4) + unitSize * pHeader->GetLaserNum()) *
  //           pHeader->GetBlockNum() + sizeof(HS_LIDAR_BODY_CRC_ME_V4) +
  //           (hasFunctionSafety(pHeader->m_u8Status) ? sizeof(HS_LIDAR_FUNC_SAFETY_ME_V4) : 0) +
  //           sizeof(HS_LIDAR_TAIL_ME_V4));
  // }
  const HS_LIDAR_TAIL_IMU_ME_V4 *pTailImu = 
    reinterpret_cast<const HS_LIDAR_TAIL_IMU_ME_V4 *>(
          (const unsigned char *)pTail + sizeof(HS_LIDAR_TAIL_ME_V4) + 
          (hasSeqNum(pHeader->m_u8Status) ? sizeof(HS_LIDAR_TAIL_SEQ_NUM_ME_V4) : 0));

  frame.scan_complete = false;
  frame.block_num = pHeader->GetBlockNum();
  frame.laser_num = pHeader->GetLaserNum();
  if(frame.block_num > 2 || frame.laser_num > DEFAULT_MAX_LASER_NUM) {
    LogError("Invalid block number or laser number");
    return -1;
  }
  frame.per_points_num = frame.block_num * frame.laser_num;
  if (frame.fParam.use_timestamp_type == 0) {
    frame.sensor_timestamp[frame.packet_num] = pTail->GetMicroLidarTimeU64(last_utc_time_);
  } else {
    frame.sensor_timestamp[frame.packet_num] = GetMicroTimeU64();
  }   
  if (frame.fParam.pcap_time_synchronization) frame.host_timestamp = GetMicroTickCountU64();

  if (frame.fParam.update_imu_flag) {
    frame.imu_config.timestamp = frame.sensor_timestamp[frame.packet_num] * 1.0 / kMicrosecondToSecond;
    frame.imu_config.imu_accel_x = pTailImu->GetIMUXAccel();  // g/s
    frame.imu_config.imu_accel_y = pTailImu->GetIMUYAccel();
    frame.imu_config.imu_accel_z = pTailImu->GetIMUZAccel();
    frame.imu_config.imu_ang_vel_x = pTailImu->GetIMUXAngVel(); // deg/s
    frame.imu_config.imu_ang_vel_y = pTailImu->GetIMUYAngVel();
    frame.imu_config.imu_ang_vel_z = pTailImu->GetIMUZAngVel();
  }

  uint16_t u16Azimuth = 0; 
  const HS_LIDAR_BODY_AZIMUTH_ME_V4 *pAzimuth =
      reinterpret_cast<const HS_LIDAR_BODY_AZIMUTH_ME_V4 *>(
          (const unsigned char *)pHeader + sizeof(HS_LIDAR_HEADER_ME_V4));
  u16Azimuth = pAzimuth->GetAzimuth();
  if (this->IsNeedFrameSplit(u16Azimuth, frame.fParam)) {
    frame.scan_complete = true;
  }
  if (u16Azimuth != last_azimuth_) {
    last_last_azimuth_ = last_azimuth_;
    last_azimuth_ = u16Azimuth;
  }
  if (frame.scan_complete) {
    // The scan is handed over next: its held columns become the organised cloud.
    DecodeOrganizedScan(frame);
    return 0;
  }
  if (frame.fParam.use_cuda) {
    memcpy(frame.jt128_buffer[frame.packet_num].data, udpPacket.buffer, 1100);
    frame.packet_num++;
    return 0;
  }
  float dist_unit = pHeader->GetDistUnit();
  float speed = pTail->GetMotorSpeed() * 0.1;
  const int rot_sign = (frame.fParam.rotation_flag > 0) ? 1 : -1;
  // Sensor-side quality gate. The JT128 weightFactor byte carries a 6-bit
  // noiseLevel (0 = clean .. 63 = worst); the lidar marks its weak edge
  // returns (e.g. beams grazing the rim of an overhead fixture, reported
  // 0.2-0.5 m short with reflectivity ~0) with 63. Dropping them here keeps
  // them out of every downstream consumer; 64 disables the gate.
  const bool has_weight_factor = hasWeightFactor(pHeader->m_u8Status);
  const uint8_t noise_level_filter = frame.fParam.noise_level_filter.load(std::memory_order_relaxed);
  if (!beam_cache_valid_ || speed != beam_cache_speed_ || rot_sign != beam_cache_rot_sign_) {
    RebuildBeamCache(speed, frame.fParam.rotation_flag);
  }
  // The same for every point of the packet.
  const double packet_timestamp =
      double(frame.sensor_timestamp[frame.packet_num]) / kMicrosecondToSecond;
  const bool correct_distance = get_correction_file_ && frame.fParam.distance_correction_flag;
  if (frame.points_num == 0) BeginOrganizedScan(frame.organized, frame.laser_num);
  for (int i = 0; i < frame.block_num; i++) {
    // int32_t block_ns_offset = OTHER_BLOCK_NS_OFFSET2 * int((pHeader->GetBlockNum() - i - 1) / (pTail->GetReturnMode() < RETURN_MODE_MULTI ? 1 : 2));
    pAzimuth =
        reinterpret_cast<const HS_LIDAR_BODY_AZIMUTH_ME_V4 *>(
            (const unsigned char *)pHeader + sizeof(HS_LIDAR_HEADER_ME_V4) + 
            (sizeof(HS_LIDAR_BODY_AZIMUTH_ME_V4) + unitSize * pHeader->GetLaserNum()) * i);
    u16Azimuth = pAzimuth->GetAzimuth();
    // Column azimuth, evaluated exactly: u16Azimuth is an integer count of
    // 0.01 deg on the wire, so this carries the sensor's own resolution and
    // introduces no quantisation of its own.
    const double col_rad = u16Azimuth * (0.01 * M_PI / 180.0);
    const float sin_col = static_cast<float>(std::sin(col_rad));
    const float cos_col = static_cast<float>(std::cos(col_rad));
    // Held for the organised cloud (see DecodeOrganizedScan): the first columns
    // of the scan, as long as there is room for them.
    const uint32_t col = frame.points_num / static_cast<uint32_t>(frame.laser_num);
    if (held_active_ && col == held_cols_ && col < held_cap_ &&
        (held_fire_count_ < kMaxHeldFire ||
         held_fire_generation_ == beam_cache_generation_)) {
      if (held_fire_count_ == 0 || held_fire_generation_ != beam_cache_generation_) {
        float* fire = held_fire_.data() + static_cast<size_t>(held_fire_count_) * 2 * held_rows_;
        memcpy(fire, fire_sin_, held_rows_ * sizeof(float));
        memcpy(fire + held_rows_, fire_cos_, held_rows_ * sizeof(float));
        held_fire_col_[held_fire_count_++] = col;
        held_fire_generation_ = beam_cache_generation_;
      }
      held_sin_[col] = sin_col;
      held_cos_[col] = cos_col;
      held_dist_unit_[col] = dist_unit;
      held_time_[col] = packet_timestamp;
      const unsigned char* unit =
          (const unsigned char *)pAzimuth + sizeof(HS_LIDAR_BODY_AZIMUTH_ME_V4);
      uint32_t* held = held_units_.data() + col;
      for (int j = 0; j < frame.laser_num; j++, unit += unitSize, held += held_cap_) {
        const HS_LIDAR_BODY_CHN_UNIT_ME_V4* pChnUnit =
            reinterpret_cast<const HS_LIDAR_BODY_CHN_UNIT_ME_V4 *>(unit);
        uint32_t range = pChnUnit->GetDistance();
        if (has_weight_factor && (pChnUnit->reserved[0] & 0x3F) >= noise_level_filter) {
          range = 0;  // a no-return (NaN), as in the loop below
        }
        *held = range | (static_cast<uint32_t>(pChnUnit->GetReflectivity()) << 16);
      }
      // The scan's first timestamp is still read from the first point.
      if (frame.points_num == 0) set_timestamp(frame.points[0], packet_timestamp);
      frame.points_num += frame.laser_num;
      held_cols_ = col + 1;
      frame.organized.cols_written = held_cols_;
      continue;
    }
    held_active_ = false;   // what is held stays the first columns of the scan
    for (int j = 0; j < frame.laser_num; j++) {
      const HS_LIDAR_BODY_CHN_UNIT_ME_V4* pChnUnit =
          reinterpret_cast<const HS_LIDAR_BODY_CHN_UNIT_ME_V4 *>(
              (const unsigned char *)pAzimuth + sizeof(HS_LIDAR_BODY_AZIMUTH_ME_V4) +
              unitSize * j);
      float distance = static_cast<float>(pChnUnit->GetDistance() * dist_unit);
      if (has_weight_factor && (pChnUnit->reserved[0] & 0x3F) >= noise_level_filter) {
        distance = 0.f;  // emitted as a no-return (NaN) so the organised layout is kept
      }

      // The point before the column's rotation: the beam's fixed direction (see
      // RebuildBeamCache) times the range, moved by the optical centre when that
      // correction applies (OpticalCenter variant: the geometric-centre point is
      // d*t + o, and it replaces both the direction and the range).
      //
      // The corrected point is used as it is. Turning it into a range and the
      // sin/cos of two angles, to multiply them back together below, cost three
      // square roots and three divisions per point for the same x, y, z.
      float hx = distance * chan_dir_x_[j];
      float hy = distance * chan_dir_y_[j];
      float hz = distance * chan_sin_el_[j];
      bool valid = !(distance < 0.001f);
      if (correct_distance && distance > 0.09f) {
        const float px = hx + optical_center.x;
        const float py = hy + optical_center.y;
        const float pz = hz + optical_center.z;
        const float dg2 = px * px + py * py + pz * pz;
        if (dg2 > 1e-12f) {
          hx = px; hy = py; hz = pz;
          valid = !(dg2 < 1e-6f);
        }
      }

      // Total azimuth = column + firetime + beam correction: the beam correction
      // is in (hx, hy) already, the other two are rotations about z.
      if (get_firetime_file_) {
        const float fs = fire_sin_[j], fc = fire_cos_[j];
        const float rx = hx * fc + hy * fs;
        const float ry = hy * fc - hx * fs;
        hx = rx; hy = ry;
      }
      // if (this->IsChannelFovFilter(...) == 1) continue;   // see header note

      float x, y, z;
      if (!valid) {
        x = std::numeric_limits<float>::quiet_NaN();
        y = std::numeric_limits<float>::quiet_NaN();
        z = std::numeric_limits<float>::quiet_NaN();
      } else {
        x = sin_col * hy + cos_col * hx;
        y = cos_col * hy - sin_col * hx;
        z = hz;
      }
      // TransformPoint(x, y, z, frame.fParam.transform);
      // int32_t ns_offset = 0;
      // if (get_firetime_file_) ns_offset = block_ns_offset + firetime_correction_[j] * 1000;
      // uint64_t every_timestamp = frame.sensor_timestamp[frame.packet_num] * 1000 + ns_offset;

      auto& ptinfo = frame.points[frame.points_num];
      set_x(ptinfo, x);
      set_y(ptinfo, y);
      set_z(ptinfo, z);
      set_intensity(ptinfo, pChnUnit->GetReflectivity());
      set_timestamp(ptinfo, packet_timestamp);
      set_ring(ptinfo, j);
      if (has_weight_factor) set_weightFactor(ptinfo, pChnUnit->reserved[0]);
      // set_timeSecond(ptinfo, every_timestamp / kNanosecondToSecondInt);
      // set_timeNanosecond(ptinfo, every_timestamp % kNanosecondToSecondInt);
      frame.points_num++;
    }
  }
  frame.packet_num++;
  return 0;
} 

//-----------------------------------
template <typename T_Point>
void Udp1_4Parser<T_Point>::SetPcapPlay(int source_type) {
  source_type_ = source_type;
}
template <typename T_Point>
void Udp1_4Parser<T_Point>::SetFrameAzimuth(float frame_start_azimuth) {
  // Determine frame_start_azimuth [0,360)
  if (frame_start_azimuth < 0.0f || frame_start_azimuth >= 360.0f) {
    frame_start_azimuth = 0.0f;
  }
  frame_start_azimuth_uint16_ = frame_start_azimuth * kResolutionInt;
}
template <typename T_Point>
void Udp1_4Parser<T_Point>::CircleRevise(int &angle) {
  while (angle < 0) {
    angle += CIRCLE;
  }
  while (angle >= CIRCLE) {
    angle -= CIRCLE;
  }
}
template <typename T_Point>
uint32_t Udp1_4Parser<T_Point>::CRCCalc(const uint8_t *bytes, int len, int zeros_num) {
  CRCInit();
  uint32_t i_crc = 0xffffffff;
  for (int i = 0; i < len; i++)
      i_crc = (i_crc << 8) ^ m_CRCTable[((i_crc >> 24) ^ bytes[i]) & 0xff];
  for (int i = 0; i < zeros_num; i++)
      i_crc = (i_crc << 8) ^ m_CRCTable[((i_crc >> 24) ^ 0) & 0xff];
  return i_crc;
}

template <typename T_Point>
void Udp1_4Parser<T_Point>::CRCInit() {
  if (crc_initialized) {
      return;
  }
  crc_initialized = true;

  uint32_t i, j, k;
  for (i = 0; i < 256; i++) {
      k = 0;
      for (j = (i << 24) | 0x800000; j != 0x80000000; j <<= 1)
          k = (k << 1) ^ (((k ^ j) & 0x80000000) ? 0x04c11db7 : 0);
      m_CRCTable[i] = k;
  }
}
template<typename T_Point>
int Udp1_4Parser<T_Point>::DecodePacket(LidarDecodedFrame<T_Point> &frame, const UdpPacket& udpPacket) {
  if (udpPacket.packet_len < 6) {   // sizeof(HS_LIDAR_PRE_HEADER)
    frame.scan_complete = false;
    return -1;
  }
  int res = 0;
  do {
    if (!get_correction_file_) {
      if (printErrorBool) {
        LogInfo("No available angle calibration files, prohibit parsing of point cloud packages");
        printErrorBool = false;
      }
      res = -1;
      break;
    }
    if (frame.packet_num >= frame.maxPackerPerFrame) {
      LogFatal("frame.packet_num(%u) out of %d", frame.packet_num, frame.maxPackerPerFrame);
      res = -1;
      break;
    }
    res = DecodePacket_true(frame, udpPacket);
  } while(0);
  //data from pcap and play rate synchronize with the host time
  if (source_type_ == 2 && frame.fParam.pcap_time_synchronization == true && res == 0) {
    if(first_packet_ == true) {
      last_host_timestamp_ = frame.host_timestamp;
      last_sensor_timestamp_ = frame.sensor_timestamp[frame.packet_num - 1];
      packet_count_ = 1;
      first_packet_ = false;
    } else {
      packet_count_ += 1;
      if (packet_count_ >= kPcapPlaySynchronizationCount) {
        int reset_time = static_cast<int>((frame.sensor_timestamp[frame.packet_num - 1] - last_sensor_timestamp_) - (frame.host_timestamp - last_host_timestamp_));
        last_host_timestamp_ = frame.host_timestamp;
        last_sensor_timestamp_ = frame.sensor_timestamp[frame.packet_num - 1];
        packet_count_ = 0;
        if (reset_time > 0) {
          std::this_thread::sleep_for(std::chrono::microseconds(reset_time));
        }
      }
    }
  }
  return res;
}
template <typename T_Point>
void Udp1_4Parser<T_Point>::TransformPoint(float& x, float& y, float& z, const TransformParam& transform)
{
  if (transform.use_flag == false) return;

  float cosa = std::cos(transform.roll);
  float sina = std::sin(transform.roll);
  float cosb = std::cos(transform.pitch);
  float sinb = std::sin(transform.pitch);
  float cosc = std::cos(transform.yaw);
  float sinc = std::sin(transform.yaw);

  float x_ = cosb * cosc * x + (sina * sinb * cosc - cosa * sinc) * y +
              (sina * sinc + cosa * sinb * cosc) * z + transform.x;
  float y_ = cosb * sinc * x + (cosa * cosc + sina * sinb * sinc) * y +
              (cosa * sinb * sinc - sina * cosc) * z + transform.y;
  float z_ = -sinb * x + sina * cosb * y + cosa * cosb * z + transform.z;
  x = x_;
  y = y_;
  z = z_; 
}

template<typename T_Point>
bool Udp1_4Parser<T_Point>::IsNeedFrameSplit(uint16_t azimuth, FrameDecodeParam &param) {
  // The first two packet dont have the information of last_azimuth_  and last_last_azimuth, so do not need split frame
  // The initial value of last_azimuth_ is -1
  // Determine the rotation direction and division
  
  int32_t division = 0;
  // If last_last_azimuth_ != -1，the packet is the third, so we can determine whether the current packet requires framing
  if (this->last_last_azimuth_ != -1) 
  {
    // Get the division
    int32_t division1 = abs(this->last_azimuth_ - this->last_last_azimuth_);
    int32_t division2 = abs(this->last_azimuth_ - azimuth);
    division = division1 > division2 ? division2 : division1 ;
    // Prevent two consecutive packets from having the same angle when causing an error in framing
    if ( division == 0) return false;
    // In the three consecutive angle values, if the angle values appear by the division of the decreasing situation,it must be reversed
    // The same is true for FOV
    if( this->last_last_azimuth_ - this->last_azimuth_ == division || this->last_azimuth_ - azimuth == division)
    {
      param.UpdateRotation(-1);
    } else {
      param.UpdateRotation(1);
    }
  } else {
    // The first  and second packet do not need split frame
    return false;
  }
  if (param.rotation_flag > 0) {
    if (this->last_azimuth_- azimuth > division)
    {
      if (frame_start_azimuth_uint16_ > this->last_azimuth_ || frame_start_azimuth_uint16_ <= azimuth) {
        return true;
      } 
      return false;
    }  
    if (this->last_azimuth_ < azimuth && this->last_azimuth_ < frame_start_azimuth_uint16_ 
        && azimuth >= frame_start_azimuth_uint16_) {
      return true;
    }
    return false;
  } else {
    if (azimuth - this->last_azimuth_ > division)
    {
      if (frame_start_azimuth_uint16_ <= this->last_azimuth_ || frame_start_azimuth_uint16_ > azimuth) {
        return true;
      } 
      return false;
    }  
    if (this->last_azimuth_ > azimuth && this->last_azimuth_ > frame_start_azimuth_uint16_ 
        && azimuth <= frame_start_azimuth_uint16_) {
      return true;
    }
    return false;
  }
}

template <typename T_Point>
void Udp1_4Parser<T_Point>::GetDistanceCorrection(LidarOpticalCenter optical_center, int &azimuth, int &elevation, float &distance, DistanceCorrectionType type) {
  if (distance <= 0.09) return;
  CircleRevise(azimuth);
  CircleRevise(elevation);
  float tx = this->cos_all_angle_[elevation] * this->sin_all_angle_[azimuth];
  float ty = this->cos_all_angle_[elevation] * this->cos_all_angle_[azimuth];
  float tz = this->sin_all_angle_[elevation];
  float d  = distance;
  if (type == GeometricCenter) {
    float B = 2 * tx * optical_center.x + 2 * ty * optical_center.y + 2 * tz * optical_center.z;
    float C = optical_center.x * optical_center.x + optical_center.y * optical_center.y + optical_center.z * optical_center.z - d * d;
    float d_opitcal = std::sqrt(B * B / 4 - C) - B / 2;
    float x = d_opitcal * tx + optical_center.x;
    float y = d_opitcal * ty + optical_center.y;
    float z = d_opitcal * tz + optical_center.z;
    azimuth = static_cast<int>(std::atan(x / y) * kHalfCircleFloat * kFineResolutionFloat / M_PI);
    elevation = static_cast<int>(std::asin(z / d) * kHalfCircleFloat * kFineResolutionFloat / M_PI);
    distance = d;
  } else if (type == OpticalCenter) {
    float x = d * tx + optical_center.x;
    float y = d * ty + optical_center.y;
    float z = d * tz + optical_center.z;
    float d_geometric_center = std::sqrt(x * x + y * y + z * z);
    azimuth = static_cast<int>(std::atan(x / y) * kHalfCircleFloat * kFineResolutionFloat / M_PI);
    elevation = static_cast<int>(std::asin(z / d_geometric_center) * kHalfCircleFloat * kFineResolutionFloat / M_PI);
    distance = d_geometric_center;
  } else {
    // It should never have been executed here.
  }
  CircleRevise(azimuth);
  CircleRevise(elevation);
}


template <typename T_Point>
int Udp1_4Parser<T_Point>::IsChannelFovFilter(int fov, int channel_index, FrameDecodeParam &param) {

  // 都启用情况下，优先级最高
  if (param.config.multi_fov_filter_ranges.size() > 0) {
    for (const auto & pair : param.config.multi_fov_filter_ranges) {
      if (fov >= pair.first && fov <= pair.second) {
        return 1;
      }
    }
  }
  // 都启用情况下，优先级次之
  if (param.config.channel_fov_filter.size() > 0 && param.config.channel_fov_filter.count(channel_index) > 0) {
    for (const auto & pair : param.config.channel_fov_filter[channel_index]) {
      if (fov >= pair.first && fov <= pair.second) {
        // printf("channel %d, %d\n", channel_index, fov);
        return 1;
      }
    }
  }
  // 都启用情况下，优先级最低
  if (param.config.fov_start != -1 && param.config.fov_end != -1) {
    if (fov < param.config.fov_start || fov > param.config.fov_end) { //不在fov范围continue
      return 1;
    }
  }

  return 0;
}

#endif