#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (C) 2026 The LineageOS Project
"""Compile Waipio/Cape DTs and apply every matching Xiaomi board overlay."""
from pathlib import Path
import argparse
import concurrent.futures
import subprocess
import json
import struct
import sys

dt = Path(__file__).resolve().parents[1]
platform = dt.parents[2]
root = platform.parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--out', type=Path, required=True)
parser.add_argument('--clang', default=str(platform/'prebuilts/clang/host/linux-x86/clang-r510928/bin/clang'))
parser.add_argument('--dtc', default=str(root/'out/host/linux-x86/bin/dtc'))
parser.add_argument('--fdtoverlay', default=str(root/'out/host/linux-x86/bin/fdtoverlay'))
parser.add_argument('--adsp-metadata', type=Path, help='Optional installed adsp.mdt for carveout size checks')
parser.add_argument('--zeus-baseline-dtb', type=Path, help='Optional working Zeus runtime DT for voltage, supply and memory checks')
args = parser.parse_args()
out = args.out.resolve()
out.mkdir(parents=True, exist_ok=True)
k = dt.parent/'sm8450-kernel'
m = dt.parent/'sm8450-modules/qcom/opensource'
includes = [
    k / 'include', k / 'scripts/dtc/include-prefixes', dt / 'qcom',
    m / 'audio-kernel/include', m / 'camera-kernel', m / 'synx-kernel',
]


def build(name):
    source = dt / 'qcom' / f'{name}.dts'
    preprocessed = out / f'{name}.pp'
    extension = '.dtbo' if 'overlay' in name else '.dtb'
    output = out / (name + extension)
    command = [
        args.clang, '-E', '-nostdinc', '-undef', '-D__DTS__',
        '-x', 'assembler-with-cpp',
        *[value for path in includes for value in ['-I', str(path)]],
        str(source), '-o', str(preprocessed),
    ]
    process = subprocess.run(command, capture_output=True, text=True)
    diagnostics = process.stderr
    if not process.returncode:
        process = subprocess.run(
            [args.dtc, '-@', '-I', 'dts', '-O', 'dtb', '-o',
             str(output), str(preprocessed)],
            capture_output=True, text=True,
        )
        diagnostics += process.stderr
    (out / f'{name}.log').write_text(diagnostics)
    return name, process.returncode, diagnostics[-2500:] if process.returncode else ''


def firmware_span(path):
    data = path.read_bytes()
    if data[:6] != b'\x7fELF\x01\x01':
        raise ValueError(f'{path}: expected little-endian ELF32 metadata')
    offset = struct.unpack_from('<I', data, 28)[0]
    entry_size, count = struct.unpack_from('<HH', data, 42)
    ranges = []
    for index in range(count):
        kind, _, _, address, _, size, flags, _ = struct.unpack_from(
            '<8I', data, offset + index * entry_size)
        # Qualcomm MDT hash segments are not part of the remote image.
        if kind == 1 and size and (flags >> 24) & 7 != 2:
            ranges.append((address & ~4095, (address + size + 4095) & ~4095))
    if not ranges:
        raise ValueError(f'{path}: no loadable image segments')
    return max(end for start, end in ranges) - min(start for start, end in ranges)


def read_nodes(path):
    data = path.read_bytes()
    offset, strings = struct.unpack_from('>II', data, 8)
    stack = []
    nodes = {}
    while True:
        token = struct.unpack_from('>I', data, offset)[0]
        offset += 4
        if token == 1:
            end = data.index(b'\0', offset)
            stack.append(data[offset:end].decode())
            offset = (end + 4) & ~3
            nodes['/'.join(stack)] = {}
        elif token == 2:
            stack.pop()
        elif token == 3:
            size, name_offset = struct.unpack_from('>II', data, offset)
            offset += 8
            end = data.index(b'\0', strings + name_offset)
            name = data[strings + name_offset:end].decode()
            nodes['/'.join(stack)][name] = data[offset:offset + size]
            offset = (offset + size + 3) & ~3
        elif token == 4:
            continue
        elif token == 9:
            break
        else:
            raise ValueError(f'{path}: invalid FDT token {token}')

    return nodes


def check_bindings(path, board, adsp_span=None):
    nodes = read_nodes(path)
    charger_path = nodes['/__symbols__']['battery_charger'].rstrip(b'\0').decode()
    charger = nodes[charger_path]
    for prop, expected in [
        ('xiaomi,side-pen-charging', board == 'liuqin'),
        ('xiaomi,wireless-reverse-charging', board in {'cupid', 'mayfly', 'thor', 'unicorn', 'zeus'}),
    ]:
        if (prop in charger) != expected:
            raise ValueError(f'{path}: expected {prop} to be {"present" if expected else "absent"}')
    phandles = {int.from_bytes(properties['phandle'], 'big'): properties
                for properties in nodes.values() if 'phandle' in properties}
    for name, properties in nodes.items():
        compatible = properties.get('compatible', b'').split(b'\0')
        parent = nodes.get(name.rpartition('/')[0], {})
        if 'cam-ahb-num-cases' in properties and 'interconnects' in properties:
            names = properties.get('interconnect-names', b'').rstrip(b'\0').split(b'\0')
            ahb = properties.get('cam-icc-path-names', b'').rstrip(b'\0')
            if not ahb or ahb not in names:
                raise ValueError(f'{path}: {name} camera CPAS must use named ICC paths')
            for child, values in nodes.items():
                if child.startswith(name + '/camera-bus-nodes/') and child.endswith('/qcom,axi-port-mnoc'):
                    port = values.get('cam-icc-path-names', b'').rstrip(b'\0')
                    if not port or port not in names:
                        raise ValueError(f'{path}: {child} has no matching CPAS ICC path')
        if b'qcom,kgsl-3d0' in compatible:
            revision_ids = {
                b'qcom,adreno-gpu-gen7-0-0': 0x07030000,
                b'qcom,adreno-gpu-gen7-0-1': 0x07030001,
            }
            for revision, chipid in revision_ids.items():
                if revision in compatible and properties.get('qcom,chipid') != struct.pack('>I', chipid):
                    raise ValueError(f'{path}: {name} lacks its Waipio GPU revision ID')
            clocks = properties.get('clocks', b'')
            position = count = 0
            while position < len(clocks):
                handle = int.from_bytes(clocks[position:position + 4], 'big')
                provider = phandles.get(handle)
                if provider is None or '#clock-cells' not in provider:
                    raise ValueError(f'{path}: {name} has an invalid GPU clock reference')
                position += 4 * (1 + int.from_bytes(provider['#clock-cells'], 'big'))
                count += 1
            names = properties.get('clock-names', b'').rstrip(b'\0').split(b'\0')
            if position != len(clocks) or count != len(names):
                raise ValueError(f'{path}: {name} GPU clocks disagree with clock-names')
        if b'qcom,sde-rsc-rpmh' in compatible:
            # rpmh.c interprets the immediate parent's data as rsc_drv.
            if 'qcom,drv-id' not in parent or 'qcom,tcs-offset' not in parent:
                raise ValueError(f'{path}: {name} must be a child of an RSC DRV')
        if b'qcom,usb-bam-msm' in compatible:
            address_cells = int.from_bytes(parent.get('#address-cells', b'\0\0\0\2'), 'big')
            size_cells = int.from_bytes(parent.get('#size-cells', b'\0\0\0\1'), 'big')
            stride = 4 * (address_cells + size_cells)
            registers = properties.get('reg', b'')
            if not stride or not registers or len(registers) % stride:
                raise ValueError(f'{path}: {name} has an invalid MMIO register encoding')
        if adsp_span is not None and b'qcom,waipio-adsp-pas' in compatible:
            handle = int.from_bytes(properties['memory-region'][:4], 'big')
            region = phandles[handle]
            _, _, high, low = struct.unpack('>4I', region['reg'])
            if (high << 32 | low) < adsp_span:
                raise ValueError(f'{path}: {name} carveout is smaller than the ADSP image')
    check_camera_iova(path, nodes)



def check_liuqin(path, overlay):
    nodes = read_nodes(path)
    symbols = nodes['/__symbols__']

    def require(condition, message):
        if not condition:
            raise ValueError(f'{path}: liuqin {message}')

    def target(name):
        return symbols[name].rstrip(b'\0').decode()

    def cells(properties, name):
        data = properties[name]
        return struct.unpack('>' + 'I' * (len(data) // 4), data)

    selection = read_nodes(overlay)['']
    require(cells(selection, 'qcom,board-id') == (0x10008, 0), 'board ID changed')
    require(cells(selection, 'xiaomi,miboard-id') == (0x10, 0), 'Mi board ID changed')
    for label in ['mpss_mem', 'modem_pas']:
        require(nodes[target(label)].get('status') == b'disabled\0',
                f'{label} is enabled on a Wi-Fi-only tablet')

    aliases = nodes['/aliases']
    for bus, label, amplifiers in [
        ('i2c15', 'qupv3_se15_i2c', {'43': b'TL\0', '40': b'TR\0'}),
        ('i2c17', 'qupv3_se17_i2c', {'40': b'BR\0', '41': b'BL\0'}),
    ]:
        parent = target(label)
        require(aliases[bus].rstrip(b'\0').decode() == parent,
                f'{bus} no longer matches the audio component names')
        for address, prefix in amplifiers.items():
            amp = nodes[parent + '/cs35l41@' + address]
            require(amp.get('sound-name-prefix') == prefix,
                    f'{bus}-{address} speaker position changed')

    adc = nodes[target('pmk8350_adc_tm')]
    require(len(cells(adc, 'io-channels')) == 16,
            'ADC7 thermal channel cells do not match the eight inputs')
    for channel in ['skin', 'flash', 'quiet', 'lcd']:
        sensor = nodes[target('pmk8350_vadc') + '/pm8350_' + channel + '_therm']
        value = cells(sensor, 'reg')
        require(len(value) == 1 and value[0] >> 8 == 1,
                f'{channel} thermistor lost PM8350 SID 1')

    camera = nodes[target('soc') + '/qcom,cam-res-mgr']
    tlmm, = cells(nodes[target('tlmm')], 'phandle')
    require(cells(camera, 'shared-pinctrl-gpios') == (tlmm, 126, 0, tlmm, 102, 0),
            'camera MCLK and reset must resolve through TLMM')
    fpc = nodes[target('soc') + '/fingerprint_fpc']
    require(fpc.get('compatible') == b'fpc,fpc1552\0',
            'fingerprint compatible does not select the FPC1552 OF profile')
    panels = [nodes[target(label)] for label in [
        'dsi_m81_36_02_0a_dualdsi_dsc_lcd_video',
        'dsi_m81_42_02_0b_dualdsi_dsc_lcd_video',
    ]]
    for panel in panels:
        require(cells(panel, 'qcom,mdss-pan-physical-width-dimension') == (148,) and
                cells(panel, 'qcom,mdss-pan-physical-height-dimension') == (237,),
                'M81 physical dimensions must be in millimetres')
        require(cells(panel, 'mi,dfps-min-latch-delay-us') == (2000,),
                'M81 timing latch minimum changed')
        rates = cells(panel, 'qcom,dsi-supported-dfps-list')
        require(set(rates) == {30, 48, 50, 60, 90, 120, 144},
                'M81 refresh-rate list changed')
        for name in ['mi,dfps-vfp', 'mi,dfps-hfp']:
            porches = cells(panel, name)
            require(len(porches) == 2 * len(rates) and
                    set(porches[::2]) == set(rates),
                    f'{name} does not cover every advertised mode')
        for rate in rates:
            name = f'mi,mdss-dsi-fps-{rate}-command'
            packets = panel.get(name, b'')
            count = 0
            while len(packets) >= 7:
                size = int.from_bytes(packets[5:7], 'big') + 7
                require(size <= len(packets), f'{rate} Hz command packet is truncated')
                packets = packets[size:]
                count += 1
            require(not packets and count == 3,
                    f'{rate} Hz pen synchronization commands are incomplete')
            require(panel.get(name + '-state') == b'dsi_lp_mode\0',
                    f'{rate} Hz pen commands must use low power command transfer')
        require(panel.get('mi,dsc-rc-profile') == b'nt37705\0',
                'M81 DSC profile differs from the compared PPS')
        require(panel.get('mi,touch-gesture-supply') == b'iovdd\0vsp\0vsn\0',
                'M81 touch gesture supplies must preserve I/O and both LCD biases')
        require(panel.get('qcom,mdss-dsi-bl-pmic-control-type') == b'bl_ctrl_wled\0',
                'panel does not use the standard raw backlight')
    backlight = nodes[target('backlight')]
    require(backlight.get('compatible') == b'kinetic,ktz8866\0',
            'KTZ8866 compatible is not consumed by the 6.6 driver')
    require(cells(backlight, 'current-num-sinks') == (6,),
            'backlight sink mask does not match the old nonzero 0x7f enable')
    levels = cells(backlight, 'brightness-levels')
    require(len(levels) == 4096 and levels[0] == 0 and levels[-1] == 2047,
            'backlight table does not map the full 12-bit range to 11-bit PWM')
    for supply, label in [('vddpos-supply', 'display_panel_vsp'),
                          ('vddneg-supply', 'display_panel_vsn')]:
        require(backlight[supply] == nodes[target(label)]['phandle'],
                f'backlight {supply} is not shared with the display regulator')


def check_camera_iova(path, nodes):
    handles = {int.from_bytes(p['phandle'], 'big'): name
               for name, p in nodes.items() if 'phandle' in p}

    def cell_count(name, property_name, default):
        parent = name.rpartition('/')[0]
        while parent in nodes:
            if property_name in nodes[parent]:
                return int.from_bytes(nodes[parent][property_name], 'big')
            if not parent:
                break
            parent = parent.rpartition('/')[0]
        return default

    def covers(start, end, ranges):
        for low, high in sorted(ranges):
            if low > start:
                break
            start = max(start, high)
            if start >= end:
                return True
        return start >= end

    for name, properties in nodes.items():
        if b'qcom,msm-cam-smmu-cb' not in properties.get('compatible', b'').split(b'\0'):
            continue
        io = nodes.get(name + '/iova-mem-map/iova-mem-region-io')
        if io is None:
            continue
        discard = properties.get('iova-region-discard', bytes(8))
        if discard != io.get('iova-region-discard', bytes(8)):
            raise ValueError(f'{path}: {name} camera discard regions disagree')
        start = int.from_bytes(io['iova-region-start'], 'big')
        end = start + int.from_bytes(io['iova-region-len'], 'big')
        discard_start, discard_size = struct.unpack('>II', discard)
        if discard_size and not start < discard_start < discard_start + discard_size < end:
            raise ValueError(f'{path}: {name} camera discard range is outside its IO region')
        if 'memory-region' not in properties:
            # Existing Cape banks still describe their legacy DMA pool.
            continue
        ranges = []
        regions = properties['memory-region']
        for offset in range(0, len(regions), 4):
            region_name = handles[int.from_bytes(regions[offset:offset + 4], 'big')]
            maps = nodes[region_name].get('iommu-addresses', b'')
            offset = 0
            while offset < len(maps):
                target = handles[int.from_bytes(maps[offset:offset + 4], 'big')]
                offset += 4
                address_bytes = 4 * cell_count(target, '#address-cells', 2)
                size_bytes = 4 * cell_count(target, '#size-cells', 1)
                map_start = int.from_bytes(maps[offset:offset + address_bytes], 'big')
                offset += address_bytes
                length = int.from_bytes(maps[offset:offset + size_bytes], 'big')
                offset += size_bytes
                if target == name:
                    ranges.append((map_start, map_start + length))
        # These camera context banks use a 32-bit IOVA layout.
        if not 0 <= start < end <= 1 << 32:
            raise ValueError(f'{path}: {name} invalid 32-bit camera IO region')
        required = [(0, start), (end, 1 << 32)]
        if discard_size:
            required.append((discard_start, discard_start + discard_size))
        for low, high in required:
            if not covers(low, high, ranges):
                raise ValueError(f'{path}: {name} IOVA reservation missing for {low:#x}..{high:#x}')


def check_zeus_baseline(path, baseline):
    current = read_nodes(path)
    reference = read_nodes(baseline)

    def regulators(nodes):
        handles = {p['phandle']: p for p in nodes.values() if 'phandle' in p}
        result = {}
        for name, properties in nodes.items():
            if 'regulator-name' not in properties:
                continue
            constraints = {key: properties.get(key) for key in
                           ['regulator-min-microvolt', 'regulator-max-microvolt']}
            # Compare supply identities, since phandle numbers change on rebuild.
            for owner in [nodes.get(name.rpartition('/')[0], {}), properties]:
                for key, value in owner.items():
                    if key.endswith('-supply'):
                        target = handles.get(value, {})
                        constraints[key] = target.get('regulator-name')
            result[properties['regulator-name']] = constraints
        return result

    old, new = regulators(reference), regulators(current)
    for name, constraints in old.items():
        if name not in new or new[name] != constraints:
            raise ValueError(f'{path}: baseline regulator mismatch: {name!r}')

    def reservations(nodes):
        return {name.rsplit('/', 1)[-1]: p['reg'] for name, p in nodes.items()
                if name.startswith('/reserved-memory/') and 'reg' in p}

    old_memory, new_memory = reservations(reference), reservations(current)
    for name, registers in old_memory.items():
        if new_memory.get(name) != registers:
            raise ValueError(f'{path}: baseline fixed reservation mismatch: {name}')
    return {'regulators': len(old), 'fixed_reservations': len(old_memory)}


cape_ids = {
    'cape': (530, b'qcom,cape\0'),
    'cape-v2': (540, b'qcom,cape-v2\0qcom,cape\0'),
    'capep': (531, b'qcom,capep\0qcom,cape\0'),
}


def check_cape(path, base):
    nodes = read_nodes(path)
    soc_id, compatible = cape_ids[base]
    root = nodes['']
    if root.get('qcom,msm-id') != struct.pack('>2I', soc_id, 0x10000):
        raise ValueError(f'{path}: incorrect {base} bootloader SoC ID')
    if root.get('compatible') != compatible:
        raise ValueError(f'{path}: incorrect {base} root compatible for PD mapper')
    if base == 'capep':
        ipa = nodes['/__symbols__']['ipa_hw'].rstrip(b'\0').decode()
        for node in ['/soc/qcom,rmnet-ipa', ipa]:
            if nodes[node].get('status') != b'disabled\0':
                raise ValueError(f'{path}: {node} is enabled on CapeP')


groups = (
    (['waipio', 'waipio-v2'], 'sm8450', ['zeus', 'cupid']),
    (cape_ids, 'sm8475', ['diting', 'liuqin', 'mayfly', 'mondrian', 'thor',
                         'unicorn', 'zizhan']),
    (['ukee'], 'sm7475', ['marble']),
)
names = [base for bases, _, _ in groups for base in bases]
names += [f'{board}-{soc}-pm8008-overlay' for _, soc, boards in groups for board in boards]
failed = False
for name, status, error in concurrent.futures.ThreadPoolExecutor().map(build, names):
    print(name, 'FAIL' if status else 'PASS', error)
    failed |= bool(status)
if failed:
    sys.exit(1)
results = []
adsp_span = firmware_span(args.adsp_metadata) if args.adsp_metadata else None
for base in cape_ids:
    check_cape(out/f'{base}.dtb', base)
for base, soc, boards in ((base, soc, boards) for bases, soc, boards in groups for base in bases):
    for board in boards:
        overlay = out/f'{board}-{soc}-pm8008-overlay.dtbo'
        combined = out/f'{base}-{board}.dtb'
        proc = subprocess.run([args.fdtoverlay, '-i', str(out/(base+'.dtb')), '-o', str(combined), str(overlay)], capture_output=True, text=True)
        print(base, board, 'FAIL' if proc.returncode else 'PASS', proc.stderr)
        failed |= bool(proc.returncode)
        binding_error = ''
        if not proc.returncode:
            try:
                check_bindings(combined, board, adsp_span)
                if base in cape_ids:
                    check_cape(combined, base)
                if board == 'liuqin':
                    check_liuqin(combined, overlay)
                if board == 'zeus' and args.zeus_baseline_dtb:
                    print('Zeus baseline:', check_zeus_baseline(combined, args.zeus_baseline_dtb))
            except ValueError as error:
                binding_error = str(error)
                print(binding_error)
                failed = True
        results.append({'base': base, 'board': board, 'passed': not proc.returncode and not binding_error})
(out / 'results.json').write_text(json.dumps(results, indent=2) + '\n')
sys.exit(1 if failed else 0)
