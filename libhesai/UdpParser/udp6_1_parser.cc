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
 * File:       udp6_1_parser.cc
 * Description: Implement Udp6_1Parser. See udp6_1_parser.h for why this is a
 *              standalone class rather than a GeneralParser subclass.
 */

#include "udp6_1_parser.h"
#include <limits>
using namespace hesai::lidar;

template<typename T_Point>
Udp6_1Parser<T_Point>::Udp6_1Parser(const std::string &lidar_type) {
  XT_type_ = lidar_type;
  // Optical-centre offsets differ between the XT-S (XTM1) and the XT32M2X
  // (XTM2); values taken from upstream's Udp6_1Parser constructor.
  if (lidar_type == STR_XTM1) {
    optical_center.setNoFlag(LidarOpticalCenter{-0.013, 0.0315, 0});
  } else if (lidar_type == STR_XTM2) {
    optical_center.setNoFlag(LidarOpticalCenter{-0.013, 0.0305, 0});
  } else {
    LogWarning("unknown XT variant '%s', optical centre left at origin", lidar_type.c_str());
  }
  LogInfo("init 6_1 %s parser", XT_type_.c_str());
  last_host_timestamp_ = 0;
  last_sensor_timestamp_ = 0;
  packet_count_ = 0;
  source_type_ = -1;
  first_packet_ = true;
  printErrorBool = true;
  frame_start_azimuth_uint16_ = 0;
  last_azimuth_ = 0;
  last_last_azimuth_ = 0;
  get_correction_file_ = false;
  get_firetime_file_ = false;
  memset(firetime_correction_, 0, sizeof(firetime_correction_));
  beam_cache_valid_ = false;
  beam_cache_speed_ = 0.f;
  beam_cache_rot_sign_ = 0;
  for (int j = 0; j < DEFAULT_MAX_LASER_NUM; ++j) {
    chan_sin_el_[j] = 0.f; chan_cos_el_[j] = 1.f;
    chan_sin_az_[j] = 0.f; chan_cos_az_[j] = 1.f;
    fire_sin_[j] = 0.f; fire_cos_[j] = 1.f;
  }
  for (int i = 0; i < 8; ++i) {
    const double a = spot_correction_angle_[i] * 0.01 * M_PI / 180.0;
    spot_sin_[i] = static_cast<float>(std::sin(a));
    spot_cos_[i] = static_cast<float>(std::cos(a));
  }
}

// Precompute the fixed part of every beam's direction. Everything here is
// constant for a given correction file + motor speed, so this runs once at
// startup and again only if the speed or rotation direction changes -- not per
// point, and not per packet.
template<typename T_Point>
void Udp6_1Parser<T_Point>::RebuildBeamCache(float speed, int rotation_flag) {
  const double kDeg2Rad = M_PI / 180.0;
  const int sign = (rotation_flag > 0) ? 1 : -1;
  for (int j = 0; j < DEFAULT_MAX_LASER_NUM; ++j) {
    const double el = correction.elevation[j] * kDeg2Rad;
    const double az = correction.azimuth[j] * kDeg2Rad;
    chan_sin_el_[j] = static_cast<float>(std::sin(el));
    chan_cos_el_[j] = static_cast<float>(std::cos(el));
    chan_sin_az_[j] = static_cast<float>(std::sin(az));
    chan_cos_az_[j] = static_cast<float>(std::cos(az));
    // firetime_correction_ holds raw microseconds; 6E-6 * us * rpm == degrees
    const double fire_deg = sign * firetime_correction_[j] * speed * 6E-6;
    fire_sin_[j] = static_cast<float>(std::sin(fire_deg * kDeg2Rad));
    fire_cos_[j] = static_cast<float>(std::cos(fire_deg * kDeg2Rad));
  }
  beam_cache_valid_ = true;
  beam_cache_speed_ = speed;
  beam_cache_rot_sign_ = sign;
}

template<typename T_Point>
Udp6_1Parser<T_Point>::~Udp6_1Parser() { LogInfo("release 6_1 parser"); }

template <typename T_Point>
void Udp6_1Parser<T_Point>::LoadCorrectionFile(const std::string lidar_correction_file) {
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

// The XT family serves its angle correction as CSV ("Channel,Elevation,Azimuth"),
// both over PTC and as the shipped XT32M2X_Angle Correction File.csv, which is
// the same format the JT128 parser already accepts.
template <typename T_Point>
int Udp6_1Parser<T_Point>::LoadCorrectionString(const char *correction_content, const int len) {
  try {
    std::string correction_content_str = correction_content;
    std::istringstream ifs(correction_content_str);
    std::string line;

    // skip first line "Laser id,Elevation,Azimuth" or "eeff"
    std::getline(ifs, line);
    float elevation_list[DEFAULT_MAX_LASER_NUM], azimuth_list[DEFAULT_MAX_LASER_NUM];
    std::vector<std::string> vfirstLine;
    split_string(vfirstLine, line, ',');
    if (vfirstLine[0] == "EEFF" || vfirstLine[0] == "eeff") {
      // skip second line
      std::getline(ifs, line);
    }

    int lineCount = 0;
    while (std::getline(ifs, line)) {
      std::vector<std::string> vLineSplit;
      split_string(vLineSplit, line, ',');
      // skip error line or hash value line
      if (vLineSplit.size() > 0 && vLineSplit[0].size() == 64) {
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
    this->get_correction_file_ = true;
    beam_cache_valid_ = false;   // corrections changed -> per-beam geometry is stale
  } catch (const std::exception &e) {
    LogFatal("load correction error: %s", e.what());
    this->get_correction_file_ = false;
    return -1;
  }
  return 0;
}

// Firetime CSV is "Channel,fire time(us)". Stored raw, in microseconds.
//
// NB this differs from Udp1_4Parser, which folds 6E-6 * kAllFineResolutionInt
// in at load time and then truncates when adding to the integer azimuth.
// Upstream's v6.1 keeps the raw value and rounds the fully-scaled product with
// doubleToInt instead. Rounding vs truncating is worth up to 1 LSB (0.01 deg)
// of azimuth per point -- measured as a ~0.8 mm mean / 68 mm worst-case point
// shift at 200 m against the upstream driver -- so this matches upstream.
template <typename T_Point>
void Udp6_1Parser<T_Point>::LoadFiretimesFile(const std::string firetimes_path) {
  try {
    std::ifstream inFile(firetimes_path, std::ios::in);
    if (inFile.is_open()) {
      std::string lineStr;
      // skip first line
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
        firetime_correction_[laserId - 1] = deltTime;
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
void* Udp6_1Parser<T_Point>::getStruct(const int type) {
  if (type == CORRECTION_STRUCT)
    return (void*)&(correction);
  else if (type == FIRETIME_STRUCT)
    return (void*)&firetime_correction_;
  return nullptr;
}

template<typename T_Point>
int Udp6_1Parser<T_Point>::DecodePacket_true(LidarDecodedFrame<T_Point> &frame, const UdpPacket& udpPacket)
{
  if (udpPacket.buffer[0] != 0xEE || udpPacket.buffer[1] != 0xFF ||
      udpPacket.buffer[2] != 6 || udpPacket.buffer[3] != 1) {
    LogDebug("Invalid point cloud");
    return -1;
  }
  const HsLidarXTV1Header *pHeader =
      reinterpret_cast<const HsLidarXTV1Header *>(
          udpPacket.buffer + sizeof(HS_LIDAR_PRE_HEADER));

  const HsLidarXTV1Tail *pTail =
      reinterpret_cast<const HsLidarXTV1Tail *>(
          (const unsigned char *)pHeader + sizeof(HsLidarXTV1Header) +
          (sizeof(HsLidarXTV1BodyAzimuth) +
           sizeof(HsLidarXTV1BodyChannelData) * pHeader->GetLaserNum()) *
          pHeader->GetBlockNum());

  frame.scan_complete = false;
  frame.block_num = pHeader->GetBlockNum();
  frame.laser_num = pHeader->GetLaserNum();
  if (frame.laser_num > DEFAULT_MAX_LASER_NUM ||
      frame.block_num * frame.laser_num > frame.maxPointPerPacket) {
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

  // The XT family has no IMU; frame.imu_config is left untouched.

  uint16_t u16Azimuth = 0;
  const HsLidarXTV1BodyAzimuth *pAzimuth =
      reinterpret_cast<const HsLidarXTV1BodyAzimuth *>(
          (const unsigned char *)pHeader + sizeof(HsLidarXTV1Header));
  u16Azimuth = pAzimuth->GetAzimuth();
  if (this->IsNeedFrameSplit(u16Azimuth, frame.fParam)) {
    frame.scan_complete = true;
  }
  if (u16Azimuth != last_azimuth_) {
    last_last_azimuth_ = last_azimuth_;
    last_azimuth_ = u16Azimuth;
  }
  if (frame.scan_complete) return 0;

  frame.lidar_state = pTail->m_u8Shutdown;
  frame.return_mode = pTail->GetReturnMode();

  float dist_unit = pHeader->GetDistUnit();
  // XT32M2X reports motor speed directly in RPM.
  float speed = pTail->GetMotorSpeed();

  // Per-beam geometry depends on the correction file, the motor speed and the
  // rotation direction; rebuild only when one of the latter two changes.
  const int rot_sign = (frame.fParam.rotation_flag > 0) ? 1 : -1;
  if (!beam_cache_valid_ || speed != beam_cache_speed_ || rot_sign != beam_cache_rot_sign_) {
    RebuildBeamCache(speed, frame.fParam.rotation_flag);
  }
  // Evaluating the azimuth for FOV filtering costs an atan2 per point, so only
  // do it when a filter is actually configured.
  const bool fov_filter_enabled =
      (frame.fParam.config.multi_fov_filter_ranges.size() > 0) ||
      (frame.fParam.config.channel_fov_filter.size() > 0) ||
      (frame.fParam.config.fov_start != -1 && frame.fParam.config.fov_end != -1);
  for (int i = 0; i < frame.block_num; i++) {
    // In a multi-return mode consecutive blocks repeat an azimuth, one per
    // echo; echo_mode_filter lets the caller keep just one of them.
    int current_block_echo_count = ((pHeader->GetEchoCount() > 0 && pHeader->GetEchoNum() > 0) ?
        ((pHeader->GetEchoCount() - 1 + i) % pHeader->GetEchoNum() + 1) : 0);
    if (frame.fParam.echo_mode_filter != 0 && current_block_echo_count != 0 &&
        frame.fParam.echo_mode_filter != current_block_echo_count) {
      continue;
    }
    pAzimuth =
        reinterpret_cast<const HsLidarXTV1BodyAzimuth *>(
            (const unsigned char *)pHeader + sizeof(HsLidarXTV1Header) +
            (sizeof(HsLidarXTV1BodyAzimuth) +
             sizeof(HsLidarXTV1BodyChannelData) * pHeader->GetLaserNum()) * i);
    u16Azimuth = pAzimuth->GetAzimuth();
    const HsLidarXTV1BodyChannelData *pChnUnit =
        reinterpret_cast<const HsLidarXTV1BodyChannelData *>(
            (const unsigned char *)pAzimuth + sizeof(HsLidarXTV1BodyAzimuth));
    // The column azimuth, evaluated exactly. u16Azimuth is an integer count of
    // 0.01 deg on the wire, so this is the sensor's own resolution, not ours.
    const double col_rad = u16Azimuth * (0.01 * M_PI / 180.0);
    const float sin_col = static_cast<float>(std::sin(col_rad));
    const float cos_col = static_cast<float>(std::cos(col_rad));
    for (int j = 0; j < frame.laser_num; j++, pChnUnit++) {
      // This loop must emit exactly one point per channel, even when the
      // return is dropped: SourceDriver::ToRosMsg reshapes the frame into an
      // organised cloud assuming a fixed stride of laser_num points per
      // azimuth column (frame.points[col * n_rings + ring]). Skipping a
      // channel would shift every later point into the wrong ring. Dropped
      // returns are therefore written as NaN, never skipped -- this is also
      // why the v1.4 parser has its FOV filter commented out. Skipping a
      // *whole* block is still safe, since that removes one entire column.
      bool drop = (this->correction.display[j] == false);
      float distance = static_cast<float>(pChnUnit->GetDistance() * dist_unit);

      // Fixed part of this beam's direction, exact (see RebuildBeamCache).
      float sin_el = chan_sin_el_[j], cos_el = chan_cos_el_[j];
      float sin_az = chan_sin_az_[j], cos_az = chan_cos_az_[j];

      // Optical-centre correction. Upstream expresses this in the per-channel
      // correction frame and then re-derives the angles with atan2/asin; here
      // the same vector is used directly, so no inverse trig is needed and
      // nothing is rounded onto an angle grid.
      if (get_correction_file_ && frame.fParam.distance_correction_flag && distance > 0.09f) {
        const float tx = cos_el * sin_az;
        const float ty = cos_el * cos_az;
        const float tz = sin_el;
        const float ox = optical_center.x, oy = optical_center.y, oz = optical_center.z;
        const float d = distance;
        const float B = 2.f * (tx * ox + ty * oy + tz * oz);
        const float C = ox * ox + oy * oy + oz * oz - d * d;
        const float disc = B * B * 0.25f - C;
        if (disc >= 0.f) {
          const float d_optical = std::sqrt(disc) - B * 0.5f;
          const float px = d_optical * tx + ox;
          const float py = d_optical * ty + oy;
          const float pz = d_optical * tz + oz;
          // sin/cos of the corrected angles straight from the vector:
          //   elevation = asin(pz / d)  ->  sin = pz/d, cos = sqrt(1 - sin^2)
          //   azimuth   = atan2(px, py) ->  sin = px/hyp, cos = py/hyp
          float s = pz / d;
          s = (s > 1.f) ? 1.f : ((s < -1.f) ? -1.f : s);
          sin_el = s;
          cos_el = std::sqrt(std::max(0.f, 1.f - s * s));
          const float hyp = std::sqrt(px * px + py * py);
          if (hyp > 1e-9f) { sin_az = px / hyp; cos_az = py / hyp; }
        }
      }

      // XT-S point-cloud layering correction, XTM1 only: rotate the beam
      // azimuth by -spot_correction_angle[index].
      if (frame.fParam.xt_spot_correction && (XT_type_ == STR_XTM1) &&
          (distance >= 0.25f && distance < 4.25f)) {
        int index = int((distance - 0.25f) / 0.5f);
        index = index > 7 ? 7 : index;
        const float ss = spot_sin_[index], sc = spot_cos_[index];
        const float ns = sin_az * sc - cos_az * ss;
        const float nc = cos_az * sc + sin_az * ss;
        sin_az = ns; cos_az = nc;
      }

      // Total azimuth = column + firetime + beam correction, by angle
      // addition. Exact; replaces the integer add + CircleRevise + LUT.
      float s1 = sin_az, c1 = cos_az;
      if (get_firetime_file_) {
        const float fs = fire_sin_[j], fc = fire_cos_[j];
        const float ns = s1 * fc + c1 * fs;
        const float nc = c1 * fc - s1 * fs;
        s1 = ns; c1 = nc;
      }
      const float sin_tot = sin_col * c1 + cos_col * s1;
      const float cos_tot = cos_col * c1 - sin_col * s1;

      if (!drop && fov_filter_enabled) {
        int fov_deg = static_cast<int>(std::atan2(sin_tot, cos_tot) * 180.0f / M_PI);
        if (fov_deg < 0) fov_deg += 360;
        if (this->IsChannelFovFilter(fov_deg, j, frame.fParam) == 1) drop = true;
      }

      float x, y, z;
      if (drop || distance < 0.001f) {
        x = std::numeric_limits<float>::quiet_NaN();
        y = std::numeric_limits<float>::quiet_NaN();
        z = std::numeric_limits<float>::quiet_NaN();
      } else {
        const float xyDistance = distance * cos_el;
        y = xyDistance * cos_tot;
        x = xyDistance * sin_tot;
        z = distance * sin_el;
      }
      TransformPoint(x, y, z, frame.fParam.transform);

      auto& ptinfo = frame.points[frame.points_num];
      set_x(ptinfo, x);
      set_y(ptinfo, y);
      set_z(ptinfo, z);
      set_intensity(ptinfo, pChnUnit->GetReflectivity());
      set_timestamp(ptinfo, double(frame.sensor_timestamp[frame.packet_num]) / kMicrosecondToSecond);
      set_ring(ptinfo, j);
      frame.points_num++;
    }
  }
  frame.packet_num++;
  return 0;
}

template <typename T_Point>
void Udp6_1Parser<T_Point>::SetPcapPlay(int source_type) {
  source_type_ = source_type;
}

template <typename T_Point>
void Udp6_1Parser<T_Point>::SetFrameAzimuth(float frame_start_azimuth) {
  // Determine frame_start_azimuth [0,360)
  if (frame_start_azimuth < 0.0f || frame_start_azimuth >= 360.0f) {
    frame_start_azimuth = 0.0f;
  }
  frame_start_azimuth_uint16_ = frame_start_azimuth * kResolutionInt;
}

template <typename T_Point>
void Udp6_1Parser<T_Point>::CircleRevise(int &angle) {
  while (angle < 0) {
    angle += CIRCLE;
  }
  while (angle >= CIRCLE) {
    angle -= CIRCLE;
  }
}

template<typename T_Point>
int Udp6_1Parser<T_Point>::DecodePacket(LidarDecodedFrame<T_Point> &frame, const UdpPacket& udpPacket) {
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
    if (first_packet_ == true) {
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
void Udp6_1Parser<T_Point>::TransformPoint(float& x, float& y, float& z, const TransformParam& transform)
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
bool Udp6_1Parser<T_Point>::IsNeedFrameSplit(uint16_t azimuth, FrameDecodeParam &param) {
  // The first two packets don't have the information of last_azimuth_ and
  // last_last_azimuth_, so they do not need a frame split.
  int32_t division = 0;
  if (this->last_last_azimuth_ != -1)
  {
    // Get the division
    int32_t division1 = abs(this->last_azimuth_ - this->last_last_azimuth_);
    int32_t division2 = abs(this->last_azimuth_ - azimuth);
    division = division1 > division2 ? division2 : division1;
    // Prevent two consecutive packets from having the same angle when causing an error in framing
    if (division == 0) return false;
    // In the three consecutive angle values, if the angle values appear by the division of the
    // decreasing situation, it must be reversed. The same is true for FOV.
    if (this->last_last_azimuth_ - this->last_azimuth_ == division || this->last_azimuth_ - azimuth == division)
    {
      param.UpdateRotation(-1);
    } else {
      param.UpdateRotation(1);
    }
  } else {
    // The first and second packet do not need split frame
    return false;
  }
  if (param.rotation_flag > 0) {
    if (this->last_azimuth_ - azimuth > division)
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
int Udp6_1Parser<T_Point>::IsChannelFovFilter(int fov, int channel_index, FrameDecodeParam &param) {
  // multi_fov_filter_ranges has the highest priority
  if (param.config.multi_fov_filter_ranges.size() > 0) {
    for (const auto & pair : param.config.multi_fov_filter_ranges) {
      if (fov >= pair.first && fov <= pair.second) {
        return 1;
      }
    }
  }
  // then the per-channel filter
  if (param.config.channel_fov_filter.size() > 0 && param.config.channel_fov_filter.count(channel_index) > 0) {
    for (const auto & pair : param.config.channel_fov_filter[channel_index]) {
      if (fov >= pair.first && fov <= pair.second) {
        return 1;
      }
    }
  }
  // and finally the global fov window
  if (param.config.fov_start != -1 && param.config.fov_end != -1) {
    if (fov < param.config.fov_start || fov > param.config.fov_end) {
      return 1;
    }
  }

  return 0;
}
