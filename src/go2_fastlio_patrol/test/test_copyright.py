# Copyright 2015 Open Source Robotics Foundation, Inc.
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

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest


@pytest.mark.copyright
@pytest.mark.linter
def test_copyright():
    package_path = Path(__file__).parents[1] / 'package.xml'
    package_text = package_path.read_text(encoding='utf-8')
    root = ET.fromstring(package_text)

    assert root.findtext('license') == 'Proprietary'
    assert root.findtext('maintainer') == 'GoGoGuard'
    assert 'TODO' not in package_text
