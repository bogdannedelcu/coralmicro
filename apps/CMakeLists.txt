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

# 2026-12-07 (sentai): legacy Coral apps (mfg_test, multicore_model_cascade, rack_test,
# usb_drive, my_project) were removed to keep the tree small and code search clean.
# Recover any of them from the tag:  git checkout archive/apps-2026-12-07 -- apps/<name>
add_subdirectory(elf_loader)
