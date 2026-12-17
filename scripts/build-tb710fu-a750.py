#!/usr/bin/env python3
"""Build the TB710FU SM8650Q-AB Adreno 750 native macOS 27.3 kernel archive.

Origin-Commit: breezeczz/UniXNU-caihong@5052611 (scripts/build_pad_a750_dma.py)
Upstream-Ref:  UniXNU/UniXNU@0c1bac3d51a3009dca1708b15a5198f4b43d057a

Compiles into build/tb710fu-a750/libTb710fuA750.a:
  1. Official 4 KiB UniXNU ArmSmmu4K, AdrenoFirmware, AdrenoPM4, and Adreno740
     (15 C++ translation units unmodified; 2 generated compile-time views in
     build/tb710fu-a750/ for Gen7 HFI 2.6.1 queue table layout and A750 39-bit
     3-level SMMU / 84 KiB SQE / ACTLR=0x32b).
  2. Official staged AGXAccelerator (scripts/build-adreno740-accelerator.py
     against scripts/data/ioaccelerator-base-abi-26C5035r.json).
  3. TB710FU board bring-up package/Tb710fuA750/ (NGPUADD2 RAM firmware reader,
     QcomRpmh, ShengGmu, and Tb710fuA750Driver.cpp).

Zero Vulkan, Turnip, metal2vulkan, or proprietary firmware blobs are compiled
or embedded into the kernel archive.
"""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

TARGET = 'arm64e-apple-ios27.0'
ADRENO740_COMMIT = '5c79c4f4097b2acf7f0cf0d93f774d39a4fa677e'
ARMSMMU4K_COMMIT = '07cc0d00fde56a0c7623f32204ad83d7123d2ad8'
FORBIDDEN_SYMBOLS = (
    'metal2vulkan',
    'libvulkan_freedreno',
    'Tb710fuGpu',
    'tb710fu_gpu_',
    'NativeBridgeMetalFrontend',
)
REQUIRED_SYMBOLS = (
    '_native_adreno_publish',
    '_native_adreno_surface_fence',
    '_native_adreno_register_display_wake',
    '_native_adreno_arm_display_watch',
    '_native_adreno_disarm_display_watch',
    '_native_adreno_display_fence_wait',
    '__ZN14AGXAccelerator10gMetaClassE',
    '_native_adreno_accelerator_allocate',
    '_tb710fu_a750_prepare_firmware',
    '_tb710fu_a750_start',
    '_tb710fu_a750_report',
    '_native_gop_handoff_call',
    '_native_gop_handoff_memory',
)


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def revision(repo: Path) -> str:
    return subprocess.check_output(['git', '-C', str(repo), 'rev-parse', 'HEAD'], text=True).strip()


def helper(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_compile_view(out_dir: Path, source: Path, replacements: dict, prefix: str = '') -> Path:
    text = source.read_text()
    for old, spec in replacements.items():
        new, expected = spec if isinstance(spec, tuple) else (spec, 1)
        actual = text.count(old)
        if actual != expected:
            raise SystemExit(
                f'Compile view anchor mismatch in {source.name}: expected {expected}, found {actual} for:\n{old}'
            )
        text = text.replace(old, new)
    dest = out_dir / source.name
    dest.write_text(prefix + text)
    return dest


def build_compile_cmd(record: dict, source: Path, dest: Path, includes: list, extra_flags: list, is_cpp: bool) -> list:
    args = record['arguments']
    cmd = []
    i = 0
    replaced = False
    while i < len(args):
        v = args[i]
        if v == record['file']:
            cmd.append(str(source))
            replaced = True
        elif v == '-o':
            cmd.extend(['-o', str(dest)])
            i += 1
        elif v in ('-MF', '-MT', '-MQ', '-MJ'):
            i += 1
        elif v in ('-MD', '-MP'):
            pass
        elif v == '-Xclang' and i + 1 < len(args) and args[i + 1].startswith('-W'):
            i += 1
        elif v.startswith('-W'):
            pass
        elif v.startswith('--target='):
            cmd.append('--target=' + TARGET)
        else:
            cmd.append(v)
        i += 1
    if not replaced:
        raise SystemExit(f'Compile record did not name its source file: {record["file"]}')
    for inc in includes:
        cmd.extend(['-I', str(inc)])
    cmd.extend([
        '-Wall', '-Wextra', '-Werror',
        '-Wno-unused-parameter',
        '-Wno-unused-function',
        '-Wno-sign-compare',
        '-Wno-missing-field-initializers',
        '-Wno-c99-designator',
        '-Wno-reserved-identifier',
        '-Wno-pre-c11-compat',
        '-Wno-ms-bitfield-padding',
        '-Wno-overriding-option',
    ])
    if is_cpp:
        cmd.extend([
            '-Wno-unnecessary-virtual-specifier',
            '-Wno-reorder-init-list',
            '-Wno-deprecated-enum-enum-conversion',
            '-Wno-overloaded-virtual',
            '-Wno-suggest-override',
            '-Wno-suggest-destructor-override',
            '-DXNU_TARGET_OS_OSX=1',
        ])
    cmd.extend(extra_flags)
    return cmd


def ensure_symlink(link: Path, target: Path, replace: bool = False) -> None:
    if link.is_symlink() and link.resolve() == target.resolve():
        return
    if link.is_symlink() and replace:
        link.unlink()
    elif link.exists() or link.is_symlink():
        raise SystemExit(f'Unexpected existing path at symlink target: {link}')
    link.parent.mkdir(parents=True, exist_ok=True)
    link.symlink_to(target, target_is_directory=True)


def main() -> None:
    device = Path(os.environ['UNIXNU_DEVICE']).resolve()
    tree = Path.cwd().resolve()
    catalog = tree / 'components.toml'
    if not catalog.is_symlink():
        raise SystemExit('Expected the fixed framework catalog link in the resolved tree')
    framework = catalog.resolve().parent
    lock = json.loads((device / 'upstream.lock.json').read_text())
    fw_commit = lock['unixnu']['commit']
    if revision(framework) != fw_commit:
        raise SystemExit('Framework revision differs from upstream.lock.json')

    submodules = {}
    for rel in ('drivers/Adreno740', 'drivers/AdrenoMetal', 'kits/ArmSmmu4K', 'kits/AdrenoFirmware', 'kits/AdrenoPM4'):
        sub_dir = framework / rel
        expected = subprocess.check_output(
            ['git', '-C', str(framework), 'rev-parse', f'{fw_commit}:{rel}'], text=True
        ).strip()
        if not sub_dir.is_dir() or revision(sub_dir) != expected:
            raise SystemExit(f'Initialize pinned UniXNU submodule {rel} ({expected[:12]}) before building')
        submodules[rel] = expected

    records = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837'
    c_record_path = records / 'bsd/DEVELOPMENT/bsd_init.o.json'
    cpp_record_path = records / 'iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
    for rp in (c_record_path, cpp_record_path):
        if not rp.is_file():
            raise SystemExit(f'Missing XNU compile record: {rp}')
    c_record = json.loads(c_record_path.read_text().strip().rstrip(','))
    cpp_record = json.loads(cpp_record_path.read_text().strip().rstrip(','))

    target = helper('tb710fu_a750_target', framework / 'scripts/kernel_target.py')

    pkg = device / 'package/Tb710fuA750'
    smmu_override = device / '.work/ArmSmmu4K'
    if smmu_override.is_dir():
        actual_smmu = revision(smmu_override)
        if actual_smmu != ARMSMMU4K_COMMIT:
            raise SystemExit(
                f'ArmSmmu4K override revision {actual_smmu[:12]} != pinned {ARMSMMU4K_COMMIT[:12]}'
            )
        smmu = smmu_override
        submodules['kits/ArmSmmu4K'] = actual_smmu
        print(f'Using pinned UniXNU/ArmSmmu4K PR #5 override ({actual_smmu[:12]})', flush=True)
    else:
        smmu = framework / 'kits/ArmSmmu4K'
    fw_kit = framework / 'kits/AdrenoFirmware'
    pm4 = framework / 'kits/AdrenoPM4'
    adreno_override = device / '.work/Adreno740'
    if adreno_override.is_dir():
        actual_adreno = revision(adreno_override)
        if actual_adreno != ADRENO740_COMMIT:
            raise SystemExit(
                f'Adreno740 override revision {actual_adreno[:12]} != pinned {ADRENO740_COMMIT[:12]}'
            )
        adreno = adreno_override
        # NativeAdrenoAccelerator.cpp includes "../AdrenoMetal/OriginalAcceleratorABI.h"
        # relative to its realpath, so expose AdrenoMetal alongside .work/Adreno740.
        ensure_symlink(adreno_override.parent / 'AdrenoMetal', framework / 'drivers/AdrenoMetal', replace=True)
        submodules['drivers/Adreno740'] = actual_adreno
        print(f'Using pinned UniXNU/Adreno740 PR #38 override ({actual_adreno[:12]})', flush=True)
    else:
        adreno = framework / 'drivers/Adreno740'
    out = tree / 'build/tb710fu-a750'
    out.mkdir(parents=True, exist_ok=True)
    archive = out / 'libTb710fuA750.a'
    archive.unlink(missing_ok=True)

    # 1. Build official staged AGXAccelerator against macOS 27.3 26C5035r IOAccelerator ABI.
    ensure_symlink(tree / 'drivers/Adreno740', adreno, replace=True)
    ensure_symlink(tree / 'drivers/AdrenoMetal', framework / 'drivers/AdrenoMetal')
    plan_src = framework / 'scripts/data/ioaccelerator-base-abi-26C5035r.json'
    plan_dst = tree / 'build/gpu-analysis/ioaccelerator-base-abi-26C5035r.json'
    plan_dst.parent.mkdir(parents=True, exist_ok=True)
    plan_dst.write_bytes(plan_src.read_bytes())
    accel_env = dict(os.environ)
    accel_env.update({
        'UNIXNU_XNU_ARCH': 'arm64e',
        'UNIXNU_IOS_VERSION': '27.0',
        'UNIXNU_XNU_TARGET': 'macosx',
        'UNIXNU_IPSW_BUILD': '26C5035r',
    })
    subprocess.run([sys.executable, str(tree / 'scripts/build-adreno740-accelerator.py')],
                   cwd=tree, env=accel_env, check=True)
    accel_dir = tree / 'build/adreno740-accelerator'
    accel_objs = [
        accel_dir / 'NativeAdrenoAccelerator.late.o',
        accel_dir / 'original-bindings.o',
        accel_dir / 'original-addresses.o',
    ]
    for ao in accel_objs:
        if not ao.is_file():
            raise SystemExit(f'Missing staged AGXAccelerator object: {ao}')

    # 2. Generate the two clean SM8650/A750 compile-time views (zero edits to .work/UniXNU).
    gen_hfi = make_compile_view(out, fw_kit / 'AdrenoHfi.c', {
        '        if(packet[2]) {*error=packet[2];return poison(h,AdrenoHfiFirmwareError);}': (
            '        if ((h->pending_header & 255u) == 12u) {\n'
            '            if (count < 4 || ((header >> 16) & 3u) != 1u ||\n'
            '                ((packet[1] ^ h->pending_header) & ~(1u << 19)))\n'
            '                return poison(h, AdrenoHfiCorrupt);\n'
            '            *error = packet[3];\n'
            '            payload[0] = packet[2];\n'
            '            *payload_words = 1;\n'
            '            complete(); v[10] = (read + padded) & (WORDS - 1); publish();\n'
            '            h->pending_header = 0;\n'
            '            return *error ? AdrenoHfiFirmwareError : AdrenoHfiSuccess;\n'
            '        }\n'
            '        if(packet[2]) {*error=packet[2];return poison(h,AdrenoHfiFirmwareError);}'
        ),
        'm[1]!=168': 'm[1]!=TB710FU_HFI_TABLE_DWORDS',
        'h->iova+(q+1)*4096': 'h->iova+TB710FU_HFI_RING_DWORD_OFFSET*4+q*4096',
        'v[2]!=(0xa00|q)': 'v[2]!=TB710FU_HFI_QUEUE_TYPE(q)',
        '*data=m+(q+1)*WORDS': '*data=m+TB710FU_HFI_RING_DWORD_OFFSET+q*WORDS',
        'shared[1]=168': 'shared[1]=TB710FU_HFI_TABLE_DWORDS',
        'v[1]=(uint32_t)iova+(q+1)*4096': 'v[1]=(uint32_t)iova+TB710FU_HFI_RING_DWORD_OFFSET*4+q*4096',
        'v[2]=0xa00|q': 'v[2]=TB710FU_HFI_QUEUE_TYPE(q)',
        '        v[6]=1;v[7]=1;v[8]=1;\n': '',
        'if(read==write) {v[8]=1;publish();return AdrenoHfiEmpty;}': 'if(read==write)return AdrenoHfiEmpty;',
        '(packet[1]>>20)==(h->pending_header>>20)':
            '((header>>16)&15)==1 && (packet[1]&~(1u<<19))==(h->pending_header&~(1u<<19))',
    }, '#include "Tb710fuA750HfiSource.h"\n')

    gen_gpu_ctx = make_compile_view(out, adreno / 'NativeAdrenoGpuContext.cpp', {
        '#include "AdrenoPM4.h"':
            '#include "AdrenoPM4.h"\n\nstatic constexpr unsigned kTbA750KernelBufferCount = 5;',
        'static const size_t kBytes[GpuBufferCount]={GpuSqeBytes,GpuRingBytes,GpuPageBytes,GpuPageBytes,GpuPageBytes,\n'
        '    GpuPreemptRecordBytes,GpuPreemptRecordBytes,GpuPageBytes,GpuPageBytes,GpuRingBytes,GpuPageBytes};':
            'static const size_t kBytes[kTbA750KernelBufferCount] =\n'
            '    {0x15000, GpuRingBytes, GpuPageBytes, GpuPageBytes, GpuPageBytes};',
        'input_bits_=NativeAdrenoSmmuInputBits(report->id2);':
            'input_bits_ = NativeAdrenoSmmuInputBits(report->id2);\n'
            '        if (input_bits_ > 39) input_bits_ = 39;',
        'unsigned i=0;!status && i<GpuBufferCount;++i':
            ('unsigned i = 0; !status && i < kTbA750KernelBufferCount; ++i', 3),
        'if(!status)status=buffers_[i].declareSynchronized();':
            'if (!status) status = buffers_[i].declareSynchronized();\n'
            '        if (!status && i) status = buffers_[i].makeWriteCombined();',
        '        report->image=p->readback;':
            '        report->image = p->readback;\n'
            '        if (!status) {\n'
            '            constexpr uint32_t kStockActlr = 0x32b;\n'
            '            const size_t offset = p->context_offset + 4;\n'
            '            uint32_t actual = 0;\n'
            '            ArmSmmu4KProgramResult invalidated{};\n'
            '            if (io->write32(io->cookie, offset, kStockActlr) || io->barrier(io->cookie) ||\n'
            '                io->read32(io->cookie, offset, &actual) || actual != kStockActlr ||\n'
            '                ArmSmmu4KInvalidateAllOwnedContext(io, bank, smmu_.configHandle(), 1000, &invalidated))\n'
            '                status = kIOReturnIOError;\n'
            '        }',
        'for(unsigned i=0;i<GpuBufferCount;++i) {':
            'for (unsigned i = 0; i < kTbA750KernelBufferCount; ++i) {',
    })

    c_sources = [
        smmu / 'ArmSmmu4K.c',
        smmu / 'ArmSmmu4KContext.c',
        smmu / 'ArmSmmu4KMmio.c',
        smmu / 'ArmSmmu4KProgram.c',
        smmu / 'ArmSmmu4KStreams.c',
        smmu / 'ArmSmmu4KLive.c',
        fw_kit / 'AdrenoFirmware.c',
        fw_kit / 'AdrenoHfiStartup.c',
        fw_kit / 'AdrenoHfiVotes.c',
        gen_hfi,
        pm4 / 'AdrenoPM4.c',
        pkg / 'Tb710fuAddon.c',
        pkg / 'QcomRpmh.c',
        pkg / 'ShengGmu.c',
        pkg / 'ShengGmuCommandDb.c',
        pkg / 'ShengGmuVotes.c',
    ]

    # The upstream weak arm64e reference still requires a symbol at static link.
    # TB710FU does not include Sheng's GPU-client scheduler.
    gen_publish = make_compile_view(out, adreno / 'NativeAdrenoPublish.cpp', {
        'extern "C" void sheng_sched_note_gpu_client_thread(void) __attribute__((weak_import));\n': '',
        '        if((method==NativeAdrenoMethodSubmit || method==NativeAdrenoMethodSubmitManifest) &&\n'
        '           !status && !connection->kernel_ && !isRenderServer(connection->name_,sizeof(connection->name_)) &&\n'
        '           &sheng_sched_note_gpu_client_thread)\n'
        '            sheng_sched_note_gpu_client_thread();\n': '',
    })

    # Caihong's retirement path synchronizes imported writes while the job
    # still holds its mapping references. Apply that ordering to the R16
    # synchronous path, which retains its per-submit access manifest.
    gen_submit = make_compile_view(out, adreno / 'NativeAdrenoSubmit.cpp', {
        # UniXNU/Adreno740@5c79c4f4 only advances fence_issued_ for preemptive
        # submission. In single-ring mode submitFramed owns the sequence.
        # Seed the software prefix from that ring, then keep the upstream
        # active-job scan so imported writes are acquired before retirement.
        '    uint32_t issued=fence_issued_;\n'
        '    uint32_t r_ret[2]={ring(0)->lastSubmitted(),0};\n':
        '    uint32_t r_ret[2]={ring(0)->lastSubmitted(),0};\n'
        '    const uint32_t issued=ring_count_==1 ? r_ret[0] : fence_issued_;\n',
        '    for(size_t i=0;i<job.count;++i) {\n'
        '        IOReturn retired=vm->retireJobAfterCompletion(job.handles[i]);\n'
        '        if(retired)status=retired;else ++stats_.references_retired;\n'
        '    }\n'
        '    if(status)return poison();\n'
        '    if(acquire_imports && vm->acquireImportedScoped(job.manifest,job.is_ws))return poison();\n':
        '    if(acquire_imports && vm->acquireImportedScoped(job.manifest,job.is_ws))return poison();\n'
        '    for(size_t i=0;i<job.count;++i) {\n'
        '        IOReturn retired=vm->retireJobAfterCompletion(job.handles[i]);\n'
        '        if(retired)status=retired;else ++stats_.references_retired;\n'
        '    }\n'
        '    if(status)return poison();\n',
    })

    # Write-combined / non-cacheable IOSurfaces (`ownerUncached()`) are mapped
    # NC-OS (`writeback=0, shareability=2`) on the producer RW path (line 368).
    # Upstream's RO import expression omitted `!entry->memory.ownerUncached()`,
    # causing WindowServer (and RO previous-frame reads) to map those same WC
    # physical pages WB-IS (`writeback=1, shareability=3`), snooping stale
    # 64-byte CPU/LLCC lines and manifesting as 16x1 px horizontal snow stripes
    # in Terminal.app and during window resize. Match `padGpuSnoopsReadImport`
    # (`UniXNU-caihong`) by excluding `ownerUncached()` from WB-IS RO snooping.
    gen_user_client = make_compile_view(out, adreno / 'NativeAdrenoUserClient.cpp', {
        '    const bool coherent=(entry->memory.imported() && native_adreno_io_coherent && !(permissions&2u)) || (!entry->memory.imported() && ownedCoherent());\n':
        '    const bool coherent=(entry->memory.imported() && native_adreno_io_coherent && !(permissions&2u) && !entry->memory.ownerUncached()) || (!entry->memory.imported() && ownedCoherent());\n',
    })

    cpp_sources = [
        adreno / 'NativeAdrenoSha256.cpp',
        adreno / 'NativeAdrenoCpInit.cpp',
        adreno / 'NativeAdrenoRing.cpp',
        adreno / 'NativeAdrenoPreempt.cpp',
        adreno / 'NativeAdrenoPwrup.cpp',
        adreno / 'NativeAdrenoCpu.cpp',
        adreno / 'NativeAdrenoMemory.cpp',
        adreno / 'NativeAdrenoPool.cpp',
        adreno / 'NativeAdrenoSmmuMemory.cpp',
        adreno / 'NativeAdrenoSmmuContext.cpp',
        gen_gpu_ctx,
        adreno / 'NativeAdrenoVm.cpp',
        gen_submit,
        gen_user_client,
        gen_publish,
        adreno / 'NativeAdrenoTimer.cpp',
        pkg / 'Tb710fuA750Driver.cpp',
    ]

    includes = [
        pkg, smmu, fw_kit, pm4, adreno, out,
        tree / '.cache/xnu-work/osfmk',
        tree / '.cache/xnu-work/libkern',
    ]

    objects = []
    for source in c_sources + cpp_sources:
        is_cpp = source.suffix == '.cpp'
        record = cpp_record if is_cpp else c_record
        obj = out / (source.stem + '.o')
        cmd = build_compile_cmd(record, source, obj, includes, [], is_cpp)
        res = subprocess.run(cmd, cwd=record['directory'], text=True,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (out / (source.stem + '.log')).write_text(res.stdout)
        if res.returncode:
            raise SystemExit(f'{source.name} compile failed:\n{res.stdout[-8000:]}')
        target.check_object(obj.read_bytes(), source.name)
        objects.append(obj)

    objects.extend(accel_objs)

    # 3. Audit symbols: zero legacy GPU contamination, all required L2 symbols defined.
    defined = subprocess.check_output(['xcrun', 'nm', '-g', '-U', '-n', *map(str, objects)], text=True)
    all_syms = subprocess.check_output(['xcrun', 'nm', *map(str, objects)], text=True)
    for bad in FORBIDDEN_SYMBOLS:
        if bad in all_syms:
            raise SystemExit(f'Forbidden legacy GPU symbol leaked into libTb710fuA750.a: {bad}')
    for sym in REQUIRED_SYMBOLS:
        if sym not in defined:
            raise SystemExit(f'Required L2 symbol missing from libTb710fuA750.a: {sym}')

    subprocess.run(['xcrun', 'ar', 'rcs', str(archive), *map(str, objects)], check=True)
    digest = sha(archive)
    (out / 'build-report.json').write_text(json.dumps({
        'archive': str(archive),
        'archive_sha256': digest,
        'framework_revision': fw_commit,
        'submodules': submodules,
        'accelerator_abi_sha256': sha(plan_src),
        'objects_sha256': {o.name: sha(o) for o in objects},
        'forbidden_symbols_checked': list(FORBIDDEN_SYMBOLS),
        'required_symbols_verified': list(REQUIRED_SYMBOLS),
    }, indent=2) + '\n')

    link_target = records / 'mach.development.bcm2837.unstripped.noctf'
    stamp = records / '.tb710fu-a750-link-input.json'
    stamp_text = json.dumps({'archive': str(archive), 'archive_sha256': digest}, indent=2) + '\n'
    prev = stamp.read_text() if stamp.is_file() else ''
    if prev != stamp_text:
        link_target.unlink(missing_ok=True)
        with tempfile.NamedTemporaryFile(mode='w', dir=records, prefix=stamp.name + '.', delete=False) as tf:
            tmp = Path(tf.name)
            tf.write(stamp_text)
        os.replace(tmp, stamp)
        print(f'TB710FU A750 archive changed: invalidated {link_target}')
    print(f'TB710FU A750 archive passed: {archive} ({digest[:12]})')


if __name__ == '__main__':
    main()
