#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Stage Xiaomi 13 Pro (nuwa) OS3.0.312.0 CS35L41 speaker Protection firmware/tuning and Forte speaker graph."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

DEVICE = Path(os.environ.get('UNIXNU_DEVICE') or Path(__file__).resolve().parents[1]).resolve()

# Written by drivers/QcomCs35l41Audio/tools/build_speaker_graph.py; AudioFirmware.c reads it by this name.
GRAPH_NAME = 'speaker.graph'

# Xiaomi 13 Pro (nuwa) OS3.0.312.0.WMBCNXM odm/firmware and odm/etc digests.
NUWA_PINNED_AUDIO_FILES: dict[str, tuple[int, str]] = {
    'cs35l41/cs35l41-dsp1-spk-prot.wmfw': (34068, 'c11cb3e25825c673a955a3519370ad77fbcd8bcf68808e8e34140a70caefcec4'),
    'cs35l41/T-cs35l41-dsp1-spk-prot.bin': (5240, '90c4cfb029f37eaf31403ca08a1bb16db88effda61250ac72bbd8c88dd586fbe'),
    'cs35l41/B-cs35l41-dsp1-spk-prot.bin': (5240, 'a2b57340ecc3a87f9eb1ecaa5d70a2ba45a45126bd6b0abd3480117fbf5982f9'),
    'cs35l41/T-music.txt': (85, '276c95c92cbad716a6a164344c28269733d94bfefe333e5047889310df570493'),
    'cs35l41/B-music.txt': (85, 'c1fba557f79a262cab6f1ba544a04e7ec367e539636cf03648f3f0064b6cfd33'),
    'cs35l41/T-handfree.txt': (99, 'e3dd5fc22b472267d8ea2d5347088e1f1230e73af0ef6102498f39696aed2da2'),
    'cs35l41/B-handfree.txt': (98, 'bf178b8a18861165dbee4a1efd4a07e15c5512bf5f3f4c3087cbf553b1832793'),
    'audio/Forte_acdb_cal.acdb': (2743250, 'ea7735d4ff39ecc5161f596c291aa97fa764f7d5f513d926e2ad3ae10c2653d8'),
    'audio/dax-default.xml': (91481, '41ae593f1eda88d4ecbe019b773773d2fd4578b604f52d3b58336de397519b06'),
    'audio/audio_policy_engine_stream_volumes.xml': (18616, '8e37d12cf1fdc3dd3cac4cc141db9282c7a3bfd89875a2393bf471c640c8427b'),
}


def verified(src: Path, size: int, sha256: str) -> Path:
    if not src.is_file():
        raise SystemExit(f'Missing nuwa audio file {src} '
                         '(extract cs35l41/* and audio/* from nuwa OS3.0.312.0 odm_a.img into .cache/firmware/nuwa/)')
    blob = src.read_bytes()
    digest = hashlib.sha256(blob).hexdigest()
    if len(blob) != size or digest != sha256:
        raise SystemExit(f'{src.name} mismatch: got {len(blob)} B sha256={digest}, want {size} B sha256={sha256}')
    return src


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--source', type=Path, default=DEVICE / '.cache/firmware/nuwa',
                        help='Directory with the extracted cs35l41 and audio files')
    args = parser.parse_args()

    header = (DEVICE / 'package/AudioFirmware.h').read_text()
    m = re.search(r'#define FUXI_AUDIO_FIRMWARE_PREFIX "([^"]+)"', header)
    if not m:
        raise SystemExit('Missing FUXI_AUDIO_FIRMWARE_PREFIX in package/AudioFirmware.h')
    prefix = m.group(1)

    source = args.source.expanduser().resolve()
    out = args.output.resolve()
    dest_dir = out / prefix
    dest_dir.mkdir(parents=True, exist_ok=True)
    files = {}
    config = {}
    for rel, (size, sha256) in NUWA_PINNED_AUDIO_FILES.items():
        src = verified(source / rel, size, sha256)
        if rel.startswith('audio/'):
            config[src.name] = src
            continue
        shutil.copy2(src, dest_dir / src.name)
        (dest_dir / src.name).chmod(0o644)
        files[src.name] = {'bytes': size, 'sha256': sha256}

    graph = dest_dir / GRAPH_NAME
    subprocess.run([sys.executable, str(DEVICE / 'drivers/QcomCs35l41Audio/tools/build_speaker_graph.py'),
                    '--acdb', str(config['Forte_acdb_cal.acdb']), '--effect', str(config['dax-default.xml']),
                    '--volumes', str(config['audio_policy_engine_stream_volumes.xml']), str(graph)], check=True)
    graph.chmod(0o644)
    files[GRAPH_NAME] = {'bytes': graph.stat().st_size, 'sha256': hashlib.sha256(graph.read_bytes()).hexdigest()}

    report = {'staged': True, 'firmware_prefix': prefix, 'directory': prefix, 'files': files}
    (out / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'Staged nuwa speaker files: {dest_dir} ({len(files)} files)')


if __name__ == '__main__':
    main()
