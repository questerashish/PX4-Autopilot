#!/usr/bin/env python3
################################################################################
#
# Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
################################################################################

import os
import sys
import tempfile
import unittest

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)

import generate_dds_topics  # noqa: E402  pylint: disable=wrong-import-position

BASE_YAML = os.path.join(SCRIPT_DIR, "dds_topics.yaml")
TEMPLATE = os.path.join(SCRIPT_DIR, "dds_topics.h.em")

OVERLAY_YAML = """
publications:
  - topic: /fmu/out/ext_nav_health
    type: px4_msgs::msg::ExtNavHealth
    rate_limit: 10.
  - topic: /fmu/out/vehicle_status
    type: px4_msgs::msg::VehicleStatus
subscriptions:
  - topic: /fmu/in/ext_nav_command
    type: px4_msgs::msg::ExtNavCommand
subscriptions_multi:
  - topic: /fmu/in/ext_aux_health
    type: px4_msgs::msg::ExtAuxHealth
    route_field: id
    max_instances: 2
"""


def _write(path, contents):
    with open(path, "w") as handle:
        handle.write(contents)


@unittest.skipIf(yaml is None, "PyYAML is required")
class MergeDdsTopicsTest(unittest.TestCase):
    def test_base_yaml_exposes_vio_and_aux_global_position(self):
        topics = generate_dds_topics.load_dds_topics(BASE_YAML)
        subscriptions = [entry["topic"] for entry in topics.get("subscriptions") or []]
        subscriptions_multi = [entry["topic"] for entry in topics.get("subscriptions_multi") or []]

        self.assertIn("/fmu/in/vehicle_visual_odometry", subscriptions)
        self.assertIn("/fmu/in/aux_global_position", subscriptions_multi)

    def test_merge_appends_overlay_topics(self):
        base = generate_dds_topics.load_dds_topics(BASE_YAML)
        overlay = yaml.safe_load(OVERLAY_YAML)
        merged = generate_dds_topics.merge_dds_topics(base, overlay, "overlay.yaml")

        pub_topics = [entry["topic"] for entry in merged["publications"]]
        sub_topics = [entry["topic"] for entry in merged["subscriptions"]]
        multi_topics = [entry["topic"] for entry in merged["subscriptions_multi"]]

        self.assertIn("/fmu/out/ext_nav_health", pub_topics)
        self.assertIn("/fmu/in/ext_nav_command", sub_topics)
        self.assertIn("/fmu/in/ext_aux_health", multi_topics)
        self.assertEqual(pub_topics.count("/fmu/out/vehicle_status"), 1)
        self.assertIn("/fmu/in/vehicle_visual_odometry", sub_topics)
        self.assertIn("/fmu/in/aux_global_position", multi_topics)

    def test_merge_rejects_type_conflict(self):
        base = {
            "publications": [
                {"topic": "/fmu/out/vehicle_status", "type": "px4_msgs::msg::VehicleStatus"}
            ]
        }
        overlay = {
            "publications": [
                {"topic": "/fmu/out/vehicle_status", "type": "px4_msgs::msg::OtherStatus"}
            ]
        }

        with self.assertRaises(ValueError):
            generate_dds_topics.merge_dds_topics(base, overlay, "overlay.yaml")

    def test_empty_overlay_is_noop(self):
        base = generate_dds_topics.load_dds_topics(BASE_YAML)
        merged = generate_dds_topics.merge_dds_topics(base, {}, "empty.yaml")
        self.assertEqual(
            [entry["topic"] for entry in merged["publications"]],
            [entry["topic"] for entry in base["publications"]],
        )

    def test_load_and_merge_from_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            overlay_path = os.path.join(tmp, "dds_topics.yaml")
            _write(overlay_path, OVERLAY_YAML)
            merged = generate_dds_topics.load_and_merge_dds_topics(BASE_YAML, [overlay_path])
            pub_topics = [entry["topic"] for entry in merged["publications"]]
            self.assertIn("/fmu/out/ext_nav_health", pub_topics)


@unittest.skipIf(yaml is None, "PyYAML is required")
class GenerateDdsTopicsCliTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import em  # noqa: F401
        except ImportError:
            raise unittest.SkipTest("empy is required to generate dds_topics.h")

    def test_generate_without_overlay_omits_external_topics(self):
        with tempfile.TemporaryDirectory() as tmp:
            generate_dds_topics.generate_dds_topics(BASE_YAML, TEMPLATE, tmp)
            header = os.path.join(tmp, "dds_topics.h")
            with open(header, "r") as handle:
                contents = handle.read()

        self.assertIn("vehicle_visual_odometry", contents)
        self.assertIn("aux_global_position", contents)
        self.assertNotIn("ext_nav_health", contents)

    def test_generate_with_overlay_includes_external_topics(self):
        with tempfile.TemporaryDirectory() as tmp:
            overlay_path = os.path.join(tmp, "dds_topics.yaml")
            _write(overlay_path, OVERLAY_YAML)
            generate_dds_topics.generate_dds_topics(
                BASE_YAML, TEMPLATE, tmp, [overlay_path]
            )
            header = os.path.join(tmp, "dds_topics.h")
            with open(header, "r") as handle:
                contents = handle.read()

        self.assertIn("ext_nav_health", contents)
        self.assertIn("uORB/topics/ext_nav_health.h", contents)
        self.assertIn("ext_nav_command", contents)
        self.assertIn("ext_aux_health", contents)
        self.assertIn("vehicle_visual_odometry", contents)
        self.assertIn("aux_global_position", contents)

    def test_cli_overlay_flag(self):
        with tempfile.TemporaryDirectory() as tmp:
            overlay_path = os.path.join(tmp, "overlay.yaml")
            _write(overlay_path, OVERLAY_YAML)
            generate_dds_topics.main([
                "--dds-topics-file", BASE_YAML,
                "--dds-topics-overlay", overlay_path,
                "--template_file", TEMPLATE,
                "--client-outdir", tmp,
            ])
            header = os.path.join(tmp, "dds_topics.h")
            with open(header, "r") as handle:
                contents = handle.read()

        self.assertIn("/fmu/out/ext_nav_health", contents)


if __name__ == "__main__":
    unittest.main()
