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

# 2026-12-07 (sentai): the Coral examples were removed to keep the tree small and the code search
# clean.  Recover any of them from the tag:  git checkout archive/examples-2026-12-07 -- examples/<name>
add_subdirectory(sentai_runtime)
# http_server: kept as reference, not built.  It no longer links since EXP-s281 (camera buffers overflow
# the m_ncamera region with the stock example memory layout).
#add_subdirectory(http_server)
