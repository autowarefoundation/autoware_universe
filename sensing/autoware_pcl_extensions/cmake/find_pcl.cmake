# Copyright 2026 The Autoware Contributors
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

if(NOT TARGET pcl_kdtree)
  include(CMakeFindDependencyMacro)
  set(_autoware_pcl_extensions_had_pcl "${PCL_FOUND}")
  find_dependency(PCL COMPONENTS common kdtree)
  # Allow ament to discover the rest of PCL when a consumer later finds pcl_ros.
  if(NOT _autoware_pcl_extensions_had_pcl)
    unset(PCL_FOUND)
  endif()
  unset(_autoware_pcl_extensions_had_pcl)
endif()
