#!/usr/bin/env python3
"""Build the TB710FU SM8650 IRIS33 QcomIris + VideoToolbox paravirtualization archive."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
DEVICE = Path(os.environ['UNIXNU_DEVICE']).resolve() if os.environ.get('UNIXNU_DEVICE') else ROOT
PACKAGE = DEVICE / 'package/Tb710fuIris'
ADSP = DEVICE / 'package/Tb710fuAdsp'
A750 = DEVICE / 'package/Tb710fuA750'
PATCHES = DEVICE / 'patches/iris33'
OUT = ROOT / 'build/tb710fu-iris'

RECORD_C = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT/startup.o.json'
RECORD_CPP = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
RECORD_BSD = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/crc32.o.json'
TARGET = 'arm64e-apple-ios27.0'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def helper(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def defer_constructor(obj, late, init):
    data = bytearray(obj.read_bytes())
    if struct.unpack_from('<I', data)[0] != 0xfeedfacf:
        raise SystemExit(f'{obj}: not a 64-bit Mach-O object')
    count = struct.unpack_from('<I', data, 16)[0]
    symtab, renamed, offset = None, 0, 32
    for _ in range(count):
        command, size = struct.unpack_from('<II', data, offset)
        if command == 0x19:
            sections = struct.unpack_from('<I', data, offset + 64)[0]
            for index in range(sections):
                section = offset + 72 + index * 80
                if data[section:section + 16].rstrip(b'\0') == b'__mod_init_func':
                    data[section:section + 16] = b'__mod_deferred\0\0'
                    flags = struct.unpack_from('<I', data, section + 64)[0]
                    struct.pack_into('<I', data, section + 64, flags & ~0xff)
                    renamed += 1
        elif command == 0x2:
            symtab = struct.unpack_from('<IIII', data, offset + 8)
        offset += size
    if not renamed:
        raise SystemExit(f'{obj}: expected eager metaclass constructor section missing')
    if symtab is None:
        raise SystemExit(f'{obj}: no symbol table')
    symoff, nsyms, stroff, _ = symtab
    external = 0
    for index in range(nsyms):
        entry = symoff + index * 16
        string, n_type = struct.unpack_from('<IB', data, entry)
        name = bytes(data[stroff + string:]).split(b'\0', 1)[0]
        if name == init.encode():
            struct.pack_into('<B', data, entry + 4, n_type | 0x01)
            external += 1
    if not external:
        raise SystemExit(f'{obj}: expected deferred constructor {init} missing from symbols')
    late.write_bytes(bytes(data))


def compile_command(record, source, output, includes, extra):
    arguments = record['arguments']
    command = []
    index = 0
    replaced = False
    output_seen = False
    while index < len(arguments):
        value = arguments[index]
        if value == record['file']:
            if not replaced:
                command.append(str(source))
                replaced = True
        elif value == '-o':
            if not output_seen:
                command.extend(['-o', str(output)])
                output_seen = True
            index += 1
        elif value in ('-MF', '-MT', '-MQ', '-MJ'):
            index += 1
        elif value in ('-MD', '-MMD', '-MP'):
            pass
        elif value == '-Xclang' and index + 1 < len(arguments) and arguments[index + 1].startswith('-W'):
            index += 1
        elif value.startswith('-Wno-'):
            command.append(value)
        elif not value.startswith('-W'):
            command.append(value)
        index += 1
    if not replaced:
        raise SystemExit(f'{record["file"]}: compile record does not name its source')
    if not output_seen:
        command.extend(['-o', str(output)])
    command = ['--target=' + TARGET if value.startswith('--target=') else value for value in command]
    command += ['-Oz', '-Wall', '-Wextra', '-Wno-overriding-option', '-Wno-unused-parameter']
    for include in includes:
        command += ['-I', str(include)]
    command += extra
    return command


def invalidate_link(digest):
    records = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837'
    target = records / 'mach.development.bcm2837.unstripped.noctf'
    stamp = records / '.tb710fu-iris-link-input.json'
    text = json.dumps({'archive_sha256': digest}, indent=2) + '\n'
    previous = stamp.read_text() if stamp.is_file() else ''
    if previous == text:
        return False
    target.unlink(missing_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', dir=records, prefix=stamp.name + '.', delete=False) as stream:
        temporary = Path(stream.name)
        stream.write(text)
    os.replace(temporary, stamp)
    return True


def main():
    device = Path(os.environ['UNIXNU_DEVICE']).resolve()
    tree = Path.cwd().resolve()
    catalog = tree / 'components.toml'
    if not catalog.is_symlink():
        raise SystemExit('Expected the fixed framework catalog link in the resolved tree')
    framework = catalog.resolve().parent
    smmu_override = device / '.work/ArmSmmu4K'
    smmu_kit = smmu_override if smmu_override.is_dir() else framework / 'kits/ArmSmmu4K'

    for record in (RECORD_C, RECORD_CPP, RECORD_BSD):
        if not record.is_file():
            raise SystemExit(f'{record} missing; build the minimal XNU kernel first')
    c_record = json.loads(RECORD_C.read_text().strip().rstrip(','))
    cpp_record = json.loads(RECORD_CPP.read_text().strip().rstrip(','))
    bsd_record = json.loads(RECORD_BSD.read_text().strip().rstrip(','))

    adapter = helper('tb710fu_ufs_adapter', device / 'scripts/build-tb710fu-ufs-adapter.py')
    target = helper('tb710fu_source_target', framework / 'scripts/kernel_target.py')

    OUT.mkdir(parents=True, exist_ok=True)
    stage = OUT / 'qcom-iris-src'
    if stage.exists():
        shutil.rmtree(stage)
    for sub in ('include', 'src', 'kernel', 'shim'):
        shutil.copytree(PACKAGE / 'qcom-iris' / sub, stage / sub)
    for patch_name in ('caihong-hfi-queues.patch', 'caihong-vpu33.patch', 'tb710fu-vt-queue-and-drc.patch'):
        subprocess.run(
            ['patch', '--batch', '--fuzz=0', '-p1', '-i', str(PATCHES / patch_name)],
            cwd=stage,
            check=True,
        )

    linux_iris = PACKAGE / 'linux-iris'
    archive = OUT / 'libTb710fuIris.a'
    archive.unlink(missing_ok=True)
    objects = []

    c_includes = [
        stage / 'include',
        stage / 'src',
        stage / 'shim',
        linux_iris,
        PACKAGE,
        ADSP,
        A750,
        smmu_kit,
    ]
    cpp_includes = [
        stage / 'include',
        stage / 'kernel',
        stage / 'shim',
        linux_iris,
        PACKAGE,
        ADSP,
        A750,
        smmu_kit,
    ]

    c_sources = (
        [PACKAGE / 'Sm8550AppsSmmu.c', PACKAGE / 'PadIrisClock.c', PACKAGE / 'Tb710fuIrisVfsFirmware.c']
        + sorted((stage / 'src').glob('*.c'))
        + [linux_iris / 'iris_vpu_buffer.c']
    )

    for source in c_sources:
        output = OUT / (source.stem + '.o')
        record = bsd_record if source.name == 'Tb710fuIrisVfsFirmware.c' else c_record
        command = compile_command(
            record, source, output, c_includes,
            ['-mgeneral-regs-only', '-Wno-implicit-fallthrough', '-Wno-sign-compare',
             '-Wno-missing-field-initializers', '-Wno-unused-function'],
        )
        result = subprocess.run(command, cwd=record['directory'], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (OUT / (source.stem + '.log')).write_text(result.stdout)
        if result.returncode:
            raise SystemExit(f'{source.name}:\n{result.stdout[-6000:]}')
        target.check_object(output.read_bytes(), source.name)
        objects.append(output)

    cpp_sources = [
        PACKAGE / 'Tb710fuIrisVideo.cpp',
        stage / 'kernel/IrisMedia.cpp',
        stage / 'kernel/VtHost.cpp',
        stage / 'kernel/VtParavirt.cpp',
    ]

    for source in cpp_sources:
        output = OUT / (source.stem + '.o')
        command = adapter.compile_command(cpp_record, source, output, cpp_includes, [])
        command = ['--target=' + TARGET if value.startswith('--target=') else value for value in command]
        command += ['-Os', '-Wno-unused-parameter', '-Wno-implicit-fallthrough',
                    '-Wno-missing-designated-field-initializers', '-Wno-sign-compare',
                    '-Wno-unused-function', '-Wno-deprecated-declarations']
        result = subprocess.run(command, cwd=cpp_record['directory'], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (OUT / (source.stem + '.log')).write_text(result.stdout)
        if result.returncode:
            raise SystemExit(f'{source.name}:\n{result.stdout[-6000:]}')
        target.check_object(output.read_bytes(), source.name)
        if source.name == 'VtParavirt.cpp':
            late = OUT / 'VtParavirt.late.o'
            defer_constructor(output, late, '__GLOBAL__sub_I_VtParavirt.cpp')
            objects.append(late)
        else:
            objects.append(output)

    subprocess.run(['xcrun', 'ar', 'rcs', str(archive), *map(str, objects)], check=True)
    digest = sha(archive)
    if invalidate_link(digest):
        print('TB710FU Iris33 archive changed: invalidated the XNU link target')
    print(f'TB710FU Iris33 archive passed: {archive} ({digest[:12]})')


if __name__ == '__main__':
    sys.exit(main())
