# Copyright 2022 Google LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# 2026-12-07 (sentai): legacy Coral libraries (a71ch, coremark, mjson, rpc, testlib, arduino,
# wifi/wiced, edgefast_bluetooth, fatfs) were removed to keep the tree small and code search clean.
# Recover any of them from the tag:  git checkout archive/legacy-libs-2026-12-07 -- libs/<name>
add_subdirectory(aifes)
add_subdirectory(audio)
add_subdirectory(CMSIS)
add_subdirectory(camera)
add_subdirectory(t5838)
add_subdirectory(cdc_acm)
add_subdirectory(cdc_eem)
add_subdirectory(cdc_ncm)
add_subdirectory(sdcard)
add_subdirectory(FreeRTOS)
add_subdirectory(msc_ums)
add_subdirectory(base)
add_subdirectory(flatbuffers)
add_subdirectory(gemmlowp)
add_subdirectory(kissfft)
add_subdirectory(lis2du12)
add_subdirectory(lis2dux12)   # board rev 2026-10 accelerometer
add_subdirectory(libjpeg)
add_subdirectory(littlefs)
add_subdirectory(levelx)
add_subdirectory(filex)
add_subdirectory(nxp)
add_subdirectory(pmic)
add_subdirectory(ruy)
add_subdirectory(tensorflow)
add_subdirectory(tpu)
add_subdirectory(usb)
