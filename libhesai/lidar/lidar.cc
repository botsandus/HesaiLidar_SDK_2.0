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
#ifndef Lidar_CC
#define Lidar_CC
#include "lidar.h"
#include <inttypes.h>
#include <stdio.h>
#include <chrono>
using namespace hesai::lidar;

// Mirrors upstream's udp_parser.h lidar_type dispatch: the XT-S family maps to
// the XTM1 variant, the XT32M2X to XTM2. Anything else (including the empty
// default) stays on the v1.4 parser.
template <typename T_Point>
std::string Lidar<T_Point>::ResolveXtVariant(const std::string &lidar_type) {
  if (lidar_type == "XT32M2X" || lidar_type == "PandarXTM") {
    return STR_XTM2;
  }
  if (lidar_type == "PandarXT" || lidar_type == "PandarXT32" ||
      lidar_type == "PandarXT-32" || lidar_type == "PandarXT-16" ||
      lidar_type == "PandarXT16" || lidar_type == "XT16") {
    return STR_XTM1;
  }
  return "";
}

template <typename T_Point>
Lidar<T_Point>::Lidar() {
  // Default to the legacy v1.4 parser; Init() swaps it for the v6.1 parser if
  // lidar_type asks for one.
  udp1_4parser_ = std::make_shared<Udp1_4Parser<T_Point>>();
  // pcap_saver_ = std::make_shared<PcapSaver>();
  frame_.resetMalloc(kMaxPacketNumPerFrame, 256);
  // is_record_pcap_ = false;
  running_ = true;
  init_running = true;
  handle_buffer_size_ = kPacketBufferSize;
  std::fill(init_finish_, init_finish_ + TotalStatus, false);
}

template <typename T_Point>
Lidar<T_Point>::~Lidar() {
  running_ = false;
  init_running = false;
  if (recieve_packet_thread_ptr_) {
    recieve_packet_thread_ptr_->join();
    recieve_packet_thread_ptr_.reset();
  }

  Logger::GetInstance().Stop();
}

template <typename T_Point>
int Lidar<T_Point>::Init(const DriverParam& param) {
    int res = -1;
    /*******************************Init log*********************************************/
    Logger::GetInstance().SetFileName(param.log_path.c_str());
    Logger::GetInstance().setLogTargetRule(param.log_Target);
    Logger::GetInstance().setLogLevelRule(param.log_level);
    // Logger::GetInstance().bindLogCallback(logCallback);
    Logger::GetInstance().Start(); 
    /**********************************************************************************/
    if (param.input_param.source_type == 1) {
      source_ = std::make_shared<SocketSource>(param.input_param.udp_port, param.input_param.multicast_ip_address);
      source_->Open();
    }
    /***************************Init source****************************************/
    udp_port_ = param.input_param.udp_port;
    if (param.input_param.source_type == 2) {
      LogError("PCAP parser not supported");
      init_finish_[FailInit] = true;
      return -1;
    }
    else if(param.input_param.source_type == 4) {
      LogFatal("Serial source not supported");
      init_finish_[FailInit] = true;
      return -1;
    }
    if (param.decoder_param.socket_buffer_size > 0) {
      source_->SetSocketBufferSize(param.decoder_param.socket_buffer_size);
    }

    frame_.fParam.Init(param);
    /********************************************************************************/
    if (param.input_param.source_type == 1 && param.input_param.is_use_ptc) {
      ptc_client_ = std::make_shared<PtcClient>(param.input_param.device_ip_address
                                                  , param.input_param.ptc_port
                                                  , false
                                                  , 1
                                                  , 2000
                                                  , 2000);
    }
    init_finish_[FaultMessParse] = true;
    LogDebug("finish 0: The basic initialisation is complete");
    
    /***************************Init decoder****************************************/
    const std::string xt_variant = ResolveXtVariant(param.input_param.lidar_type);
    if (!xt_variant.empty()) {
      udp1_4parser_.reset();
      udp6_1parser_ = std::make_shared<Udp6_1Parser<T_Point>>(xt_variant);
    } else if (!param.input_param.lidar_type.empty()) {
      LogWarning("unrecognised lidar_type '%s', falling back to the v1.4 (JT128) parser",
                 param.input_param.lidar_type.c_str());
    }
    if (udp6_1parser_) {
      udp6_1parser_->SetPcapPlay(param.input_param.source_type);
      udp6_1parser_->SetFrameAzimuth(param.decoder_param.frame_start_azimuth);
    } else {
      udp1_4parser_->SetPcapPlay(param.input_param.source_type);
      udp1_4parser_->SetFrameAzimuth(param.decoder_param.frame_start_azimuth);
    }
    switch (param.input_param.source_type)
    {
    case 1:
      if (param.input_param.is_use_ptc) {
        while (ptc_client_ != nullptr && (!ptc_client_->IsOpen()) && init_running) {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (LoadCorrectionForUdpParser() == -1) {
          LogError("---Failed to obtain correction file from lidar!---");
          LoadCorrectionFile(param.input_param.correction_file_path);
        }
      }
      else {
        LoadCorrectionFile(param.input_param.correction_file_path);
      }
      break;
    case 2:
      LoadCorrectionFile(param.input_param.correction_file_path);
      break;
    case 3:
      LoadCorrectionFile(param.input_param.correction_file_path);
      break;
    case 4:
      break;
    default:
      break;
    }
    const bool correction_ok = udp6_1parser_ ? udp6_1parser_->isSetCorrectionSucc()
                                             : udp1_4parser_->isSetCorrectionSucc();
    if (param.input_param.require_correction && !correction_ok) {
      LogFatal("---Angle correction failed to load and require_correction is set; aborting driver initialisation.---");
      init_finish_[FailInit] = true;
      return -1;
    }
    LoadFiretimesFile(param.input_param.firetimes_path);
    init_finish_[PointCloudParse] = true;
    LogDebug("finish 2: The angle calibration file is finished loading");
    /********************************************************************************/
    res = 0;
    return res;
}

template <typename T_Point>
int Lidar<T_Point>::GetOnePacket(UdpPacket **packet) {
  if (origin_packets_buffer_.try_get_front_ptr(packet))  return 0;
  else  return -1;
}

template <typename T_Point>
void Lidar<T_Point>::PopOnePacket() {
  origin_packets_buffer_.pop_front_ptr();
}

template <typename T_Point>
int Lidar<T_Point>::LoadCorrectionForUdpParser() {
  if (ptc_client_ == nullptr) return -1;
  u8Array_t sData;
  if (ptc_client_->GetCorrectionInfo(sData) != 0) {
    LogWarning("LoadCorrectionForUdpParser get correction info fail");
    return -1;
  }
  correction_string_ = sData;
  if (udp6_1parser_) {
    return udp6_1parser_->LoadCorrectionString(
        (char *)sData.data(), sData.size());
  } else if (udp1_4parser_) {
    return udp1_4parser_->LoadCorrectionString(
        (char *)sData.data(), sData.size());
  } else {
    LogError("udp_parser_ nullptr");
    return -1;
  }
}

template <typename T_Point>
int Lidar<T_Point>::DecodePacket(LidarDecodedFrame<T_Point> &frame, const UdpPacket& udp_packet) {
  if (udp6_1parser_) return udp6_1parser_->DecodePacket(frame, udp_packet);
  return udp1_4parser_->DecodePacket(frame, udp_packet);
}

template <typename T_Point>
int Lidar<T_Point>::LoadCorrectionFromROSbag() {
  if (udp6_1parser_) {
    return udp6_1parser_->LoadCorrectionString(
        (char *)correction_string_.data(), correction_string_.size());
  }
  return udp1_4parser_->LoadCorrectionString(
        (char *)correction_string_.data(), correction_string_.size());
}

template <typename T_Point>
void Lidar<T_Point>::LoadCorrectionFile(const std::string correction_path) {
  if (udp6_1parser_) udp6_1parser_->LoadCorrectionFile(correction_path);
  else udp1_4parser_->LoadCorrectionFile(correction_path);
  return;
}

template <typename T_Point>
int Lidar<T_Point>::LoadCorrectionString(const char *correction_string, const int len) {
  if (udp6_1parser_) return udp6_1parser_->LoadCorrectionString(correction_string, len);
  return udp1_4parser_->LoadCorrectionString(correction_string, len);
}
template <typename T_Point>
void Lidar<T_Point>::LoadFiretimesFile(const std::string path) {
  if (udp6_1parser_) udp6_1parser_->LoadFiretimesFile(path);
  else udp1_4parser_->LoadFiretimesFile(path);
  return;
}


template <typename T_Point>
bool Lidar<T_Point>::IsPlayEnded()
{
  if (!source_)
  {
    return false;
  }
  return source_->is_pcap_end;
}

template <typename T_Point>
void Lidar<T_Point>::SetSource(Source **source) {
  source_.reset(*source);
}

template <typename T_Point>
Udp1_4Parser<T_Point> *Lidar<T_Point>::GetUdpParser() { return udp1_4parser_.get(); }

#endif