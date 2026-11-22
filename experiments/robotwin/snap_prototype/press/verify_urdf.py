"""Record the registered P0 URDF identity gate without changing either input."""
import argparse
import difflib
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream', type=Path, required=True)
    parser.add_argument('--vendor', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    upstream = args.upstream.read_bytes()
    vendor = args.vendor.read_bytes()
    old_name = b'name="linkerhand_l25_left"'
    new_name = b'name="linkerhand_g20_left.urdf"'
    name_only = upstream.replace(old_name, new_name, 1)
    old_xml, new_xml = ET.fromstring(upstream), ET.fromstring(vendor)
    old_xml.set('name', new_xml.get('name'))
    record = {
        'gate': 'P0: only the robot name may differ',
        'upstream_sha256': hashlib.sha256(upstream).hexdigest(),
        'vendor_sha256': hashlib.sha256(vendor).hexdigest(),
        'upstream_bytes': len(upstream),
        'vendor_bytes': len(vendor),
        'upstream_final_newline': upstream.endswith(b'\n'),
        'vendor_final_newline': vendor.endswith(b'\n'),
        'upstream_robot_name': ET.fromstring(upstream).get('name'),
        'vendor_robot_name': new_xml.get('name'),
        'name_substitution_count': upstream.count(old_name),
        'byte_identical_after_robot_name_change': name_only == vendor,
        'byte_identical_after_robot_name_change_and_one_final_newline_removal':
            name_only[:-1] == vendor and name_only.endswith(b'\n'),
        'xml_identical_after_robot_name_change':
            ET.tostring(old_xml) == ET.tostring(new_xml),
        'pass_gate': name_only == vendor,
        'decision': 'STOP: ask reviewer whether the final newline difference is permitted',
        'normalization_applied_to_inputs': False,
    }
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'urdf_identity.json').write_text(json.dumps(record, indent=2) + '\n')
    # splitlines(keepends=True) and the explicit JSON newline fields retain the
    # otherwise easy-to-miss EOF distinction.
    difference = ''.join(difflib.unified_diff(
        upstream.decode().splitlines(keepends=True),
        vendor.decode().splitlines(keepends=True),
        fromfile='upstream/linkerhand_l25_left.urdf',
        tofile='vendor/linkerhand_g20_left.urdf'))
    (args.output / 'urdf.diff').write_text(difference)
    print(json.dumps(record, indent=2))
    return 0 if record['pass_gate'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
