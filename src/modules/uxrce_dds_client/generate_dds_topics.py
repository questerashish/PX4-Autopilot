#!/usr/bin/env python3
################################################################################
#
# Copyright 2017 Proyectos y Sistemas de Mantenimiento SL (eProsima).
# Copyright (c) 2018-2023 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice, this
# list of conditions and the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice,
# this list of conditions and the following disclaimer in the documentation
# and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its contributors
# may be used to endorse or promote products derived from this software without
# specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
################################################################################

# This script can generate the client code based on a set of topics
# to sent and set to receive.

import sys
import os
import argparse
import copy
import re
import yaml

TOPIC_SECTIONS = ("publications", "subscriptions", "subscriptions_multi")


def load_dds_topics(path):
    """Load a dds_topics.yaml file. Empty files become an empty mapping."""
    with open(path, "r") as yaml_file:
        loaded = yaml.safe_load(yaml_file)

    if loaded is None:
        return {}

    if not isinstance(loaded, dict):
        raise ValueError(f"{path}: expected a YAML mapping of DDS topic lists")

    return loaded


def _topic_identity(section, entry, source):
    if not isinstance(entry, dict):
        raise ValueError(f"{source}: {section} entries must be mappings")

    topic = entry.get("topic")
    msg_type = entry.get("type")

    if not topic or not msg_type:
        raise ValueError(f"{source}: each {section} entry needs 'topic' and 'type'")

    if section == "publications":
        instance = entry.get("instance", 0)
        if not (type(instance) is int and instance >= 0):
            raise TypeError("`instance` must be a non negative integer")
        return (topic, instance)

    return topic


def merge_dds_topics(base, overlay, overlay_source="overlay"):
    """Append overlay publications/subscriptions onto a base topic map.

    Duplicate topic identities with the same type are skipped. A duplicate
    identity with a different type is an error so overlays cannot silently
    rewrite the in-tree bridge.
    """
    merged = copy.deepcopy(base) if base else {}

    for section in TOPIC_SECTIONS:
        merged[section] = list(merged.get(section) or [])

    index = {section: {} for section in TOPIC_SECTIONS}

    for section in TOPIC_SECTIONS:
        for entry in merged[section]:
            identity = _topic_identity(section, entry, "base")
            index[section][identity] = entry

    overlay = overlay or {}

    for section in TOPIC_SECTIONS:
        for entry in overlay.get(section) or []:
            identity = _topic_identity(section, entry, overlay_source)
            existing = index[section].get(identity)

            if existing is None:
                cloned = copy.deepcopy(entry)
                merged[section].append(cloned)
                index[section][identity] = cloned
            elif existing.get("type") != entry.get("type"):
                raise ValueError(
                    f"{overlay_source}: {section} topic {entry.get('topic')!r} "
                    f"type {entry.get('type')!r} conflicts with existing type "
                    f"{existing.get('type')!r}"
                )

    return merged


def load_and_merge_dds_topics(base_path, overlay_paths=None):
    merged = load_dds_topics(base_path)

    for overlay_path in overlay_paths or []:
        merged = merge_dds_topics(merged, load_dds_topics(overlay_path), overlay_path)

    return merged


def process_message_type(msg_type, namespace, all_type_includes):
    # Add namespace to topic
    msg_type['topic'] = f"/{namespace}{msg_type['topic']}" if namespace else msg_type['topic']

    # eg TrajectoryWaypoint from px4_msgs::msg::TrajectoryWaypoint
    simple_base_type = msg_type['type'].split('::')[-1]

    # eg TrajectoryWaypoint -> trajectory_waypoint
    base_type_name_snake_case = re.sub(r'(?<!^)(?=[A-Z])', '_', simple_base_type).lower()
    all_type_includes.append(base_type_name_snake_case)
    # simple_base_type: eg vehicle_status
    msg_type['simple_base_type'] = base_type_name_snake_case
    # dds_type: eg px4_msgs::msg::dds_::VehicleStatus_
    msg_type['dds_type'] = msg_type['type'].replace("::msg::", "::msg::dds_::") + "_"
    # topic_simple: eg vehicle_status
    msg_type['topic_simple'] = msg_type['topic'].split('/')[-1]

    # publish_interval_ms: maps the optional rate_limit (Hz) to the orb_set_interval
    # gate, which is expressed in integer milliseconds. An unlimited rate (0) also
    # makes the bridge drain the whole uORB queue each poll wakeup instead of
    # forwarding only the latest sample (see SendTopicsSubs::update).
    #   absent                  -> None: template uses UXRCE_DEFAULT_POLL_INTERVAL_MS
    #   0 or 'unlimited'/'off'   -> 0: rate limiting disabled, drain the whole queue
    #   N > 0                    -> round(1000/N), clamped to a >=1ms floor (anything finer
    #                               than 1ms cannot be expressed and must use 'unlimited')
    rate = msg_type.get('rate_limit', None)
    if rate is None:
        msg_type['publish_interval_ms'] = None
    elif (isinstance(rate, str) and rate.strip().lower() in ('unlimited', 'off', 'none')) \
            or (isinstance(rate, (int, float)) and rate <= 0):
        msg_type['publish_interval_ms'] = 0
    elif isinstance(rate, (int, float)):
        msg_type['publish_interval_ms'] = max(1, round(1000.0 / float(rate)))
    else:
        raise ValueError(f"invalid rate_limit {rate!r} for topic {msg_type['topic']}: "
                         "expected a positive number, 0, or 'unlimited'")

    # Optional per-publisher QoS options from YAML 'options:' field.
    # Converts e.g. {cc: block, express: true} -> "cc=block,express=true"
    opts = msg_type.get('options', None)
    if opts and isinstance(opts, dict):
        # Normalize booleans to lowercase strings expected by the parser.
        msg_type['pub_options_str'] = ','.join(
            f"{k}={str(v).lower() if isinstance(v, bool) else v}" for k, v in opts.items()
        )
    else:
        msg_type['pub_options_str'] = ''


def process_message_instance(msg_type):
    if 'instance' in msg_type:
        # if instance is given, check if it is a non negative integer
        if not (type(msg_type['instance']) is int and msg_type['instance'] >= 0) :
            raise TypeError("`instance` must be a non negative integer")
        # add trailing instance to topic name
        msg_type['topic'] = f"{msg_type['topic']}{msg_type['instance']}"
    else:
        # if instance is not given,
        msg_type['instance'] = 0


def generate_dds_topics(yaml_file, template_file, clientdir, overlay_files=None):
    import em

    # Client files output path
    client_out_dir = os.path.abspath(clientdir)
    template_file = os.path.join(template_file)

    # Make sure output directory exists:
    if not os.path.isdir(client_out_dir):
        os.makedirs(client_out_dir)

    output_file = os.path.join(client_out_dir, os.path.basename(template_file).replace(".em", ""))
    folder_name = os.path.dirname(output_file)

    if not os.path.exists(folder_name):
        os.makedirs(folder_name)

    msg_map = load_and_merge_dds_topics(yaml_file, overlay_files)

    # Get DDS namespace from environment, default to empty string
    namespace = os.getenv('PX4_UXRCE_DDS_NS', '')

    merged_em_globals = {}
    all_type_includes = []

    merged_em_globals['namespace'] = namespace

    pubs = msg_map.get('publications') or []
    for p in pubs:
        process_message_type(p, namespace, all_type_includes)
        process_message_instance(p)

    merged_em_globals['publications'] = pubs

    subs = msg_map.get('subscriptions') or []
    for s in subs:
        process_message_type(s, namespace, all_type_includes)

    merged_em_globals['subscriptions'] = subs

    subs_multi = msg_map.get('subscriptions_multi') or []
    for sd in subs_multi:
        process_message_type(sd, namespace, all_type_includes)

    merged_em_globals['subscriptions_multi'] = subs_multi

    merged_em_globals['type_includes'] = sorted(set(all_type_includes))

    # run interpreter
    ofile = open(output_file, 'w')
    interpreter = em.Interpreter(output=ofile, globals=merged_em_globals, options={em.RAW_OPT: True, em.BUFFERED_OPT: True})

    try:
        with open(template_file) as template_handle:
            interpreter.file(template_handle)
    except OSError:
        ofile.close()
        os.remove(output_file)
        raise

    interpreter.shutdown()
    ofile.close()
    return output_file


def parse_args(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("-y", "--dds-topics-file", dest='yaml_file', type=str,
                        help="Setup topics file path, by default using 'dds_topics.yaml'")

    parser.add_argument("--dds-topics-overlay", dest='overlay_files', action='append', default=[],
                        help="Optional extra dds_topics.yaml overlay merged after the base file. Repeatable.")

    parser.add_argument("-t", "--template_file", dest='template_file', type=str,
                        help="DDS topics template file")

    parser.add_argument("-u", "--client-outdir", dest='clientdir', type=str,
                        help="Client output dir, by default using relative path 'src/modules/uxrce_dds_client'", default=None)

    args = parser.parse_args(argv)

    if not args.yaml_file or not args.template_file or not args.clientdir:
        parser.print_usage()
        sys.exit(-1)

    return args


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv

    if len(argv) < 1:
        parse_args(["-h"])

    args = parse_args(argv)
    generate_dds_topics(args.yaml_file, args.template_file, args.clientdir, args.overlay_files)


if __name__ == "__main__":
    main()
