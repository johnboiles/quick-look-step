#!/usr/bin/env bash
# Build a private, pinned OCCT kernel and link the existing bridge into one DSO.
# No installed apps, global environment, root build.rs, or native source is edited.
set -euo pipefail

task_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
kernel_source="$task_root/third_party/OCCT-7_8_1"
kernel_root="$task_root/third_party/occt-static"
kernel_build="$kernel_root/build"
kernel_install="$kernel_root/install"
kernel_logs="$kernel_root/logs"
kernel_jobs=${STEPFAST_STATIC_JOBS:-2}
kernel_stage=${1:-help}
kernel_os=$(uname -s)

case "$kernel_jobs" in 1|2) ;; *) echo 'STEPFAST_STATIC_JOBS must be 1 or 2' >&2; exit 2;; esac
case "$kernel_os" in Darwin) kernel_suffix=dylib;; Linux) kernel_suffix=so;; *) echo 'This script supports macOS/Linux toolchains only.' >&2; exit 2;; esac
kernel_bridge="$kernel_root/libstepfast_occt.$kernel_suffix"

if [[ "$kernel_stage" == help || "$kernel_stage" == --help || "$kernel_stage" == -h ]]; then
  cat <<'EOF'
Usage: tools/build_occt_static.sh configure|build|link|smoke|validate|measure|all

  configure  Verify the explicitly patched private source, then generate Ninja.
  build      Compile selected toolkit closure and install privately (max 2 jobs).
  link       Link current native/stepfast.cpp against the private static archives.
  smoke      Run complete, valid box and colored assembly STEP cases.
  validate   Compare both bridges on manifest expect=success fixtures only.
  measure    Alternate fresh-process box runs against the development bridge.
  all        Configure, compile, link and smoke (coordinate before invoking).

Before configure, run tools/apply_occt_patches.py apply on the private source
with the unchanged official archive and a new report outside that source tree.
Everything is written under ignored third_party/occt-static/. SDKROOT, CC and
CXX may be supplied per command. No fast-math, downloads, root/app changes, or
automatic replacement of the normal development bridge. STEPFAST_STATIC_JOBS
may be 1 or 2; default 2. Runtime selection uses STEPFAST_OCCT_BRIDGE explicitly.
STEPFAST_STATIC_BASELINE_BRIDGE can pin an existing development bridge for the
measure stage if target/release has since selected the new static candidate.
EOF
  exit 0
fi

[[ -f "$kernel_source/src/Standard/Standard_Version.hxx" ]] || { echo 'Run tools/setup_occt.py first; pinned OCCT source is missing.' >&2; exit 2; }
mkdir -p "$kernel_root" "$kernel_logs"
if [[ "$kernel_os" == Darwin && -z "${SDKROOT:-}" ]]; then
  known_sdk=/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX26.5.sdk
  if [[ -d "$known_sdk" ]]; then export SDKROOT="$known_sdk"; else export SDKROOT=$(xcrun --sdk macosx --show-sdk-path); fi
fi

configure_kernel() {
  python3 - "$kernel_source" "$kernel_root" "$task_root/tools" <<'PY'
import hashlib, json, pathlib, re, sys
source, destination, helpers = map(pathlib.Path, sys.argv[1:])
sys.path.insert(0, str(helpers))
from apply_occt_patches import verify_source
version = (source / 'src/Standard/Standard_Version.hxx').read_text()
for key, value in [('MAJOR',7),('MINOR',8),('MAINTENANCE',1)]:
    assert re.search(r'#\s*define\s+OCC_VERSION_'+key+r'\s+'+str(value)+r'\b',version), 'Expected OCCT 7.8.1'
archive = destination / 'occt-7.8.1.tar.gz'
if not archive.exists(): archive = source.parent / 'occt-7.8.1.tar.gz'
expected = '7321af48c34dc253bf8aae3f0430e8cb10976961d534d8509e72516978aa82f5'
if not archive.is_file(): raise SystemExit('Pinned archive missing; run tools/setup_occt.py, or retain occt-7.8.1.tar.gz under third_party/occt-static/')
# Applying the patch is a separate explicit preparation step, never hidden here.
# The verifier checks every original file, exact two declared postimages, and
# the source-only file inventory against the unchanged official archive.
patch_verification, _ = verify_source(source, archive, "patched")
checked = patch_verification['source_archive_files_checked']
seen, external = set(), set()
def visit(name):
    if name in seen: return
    seen.add(name)
    for value in (source/'src'/name/'EXTERNLIB').read_text().splitlines():
        value=value.strip()
        if value.startswith('TK') or value=='TKernel': visit(value)
        elif value: external.add(value)
# OCCT 7.8.1 STEPCAFControl_Provider includes BinXCAFDrivers.hxx but omits
# TKBinXCAF from TKDESTEP/EXTERNLIB; explicitly include that header dependency.
requested = ['TKDESTEP','TKMesh','TKXCAF','TKBinXCAF']
for name in requested: visit(name)
(destination/'toolkits.txt').write_text('\n'.join(sorted(seen))+'\n')
ordered, visited = [], set()
def ordered_visit(name):
    if name in visited: return
    visited.add(name)
    for dependency in (source/'src'/name/'EXTERNLIB').read_text().split():
        if dependency in seen: ordered_visit(dependency)
    ordered.append(name)
ordered_visit('TKernel')
for name in sorted(seen): ordered_visit(name)
(destination/'toolkits-link-order.txt').write_text('\n'.join(ordered)+'\n')
(destination/'provenance.json').write_text(json.dumps({'occt_version':'7.8.1','archive_sha256':expected,'archive_path':str(archive),'archive_verified':True,'source_archive_files_checked':checked,'source_archive_differences':patch_verification['source_archive_differences'],'source_patch_verification':patch_verification,'source':str(source),'requested_toolkits':requested,'toolkit_closure':sorted(seen),'external_hooks_before_disabling_options':sorted(external)},indent=2)+'\n')
print('Selected',len(seen),'toolkits:',', '.join(sorted(seen)))
PY
  local platform_args=()
  if [[ "$kernel_os" == Darwin ]]; then
    platform_args+=("-DCMAKE_OSX_SYSROOT=$SDKROOT" "-DCMAKE_OSX_DEPLOYMENT_TARGET=11.0" "-DCMAKE_OSX_ARCHITECTURES=$(uname -m)")
  fi
  cmake -S "$kernel_source" -B "$kernel_build" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_LIBRARY_TYPE=Static -DBUILD_OPT_PROFILE=Default \
    -DBUILD_RELEASE_DISABLE_EXCEPTIONS=OFF -DBUILD_CPP_STANDARD=C++17 \
    -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON -DCMAKE_EXPORT_PACKAGE_REGISTRY=OFF \
    '-DCMAKE_C_FLAGS_RELEASE=-O3 -DNDEBUG' '-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG' \
    '-DCMAKE_C_FLAGS=-fvisibility=hidden -fno-fast-math' \
    '-DCMAKE_CXX_FLAGS=-fvisibility=hidden -fvisibility-inlines-hidden -fno-fast-math' \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DBUILD_MODULE_FoundationClasses=OFF -DBUILD_MODULE_ModelingData=OFF \
    -DBUILD_MODULE_ModelingAlgorithms=OFF -DBUILD_MODULE_Visualization=OFF \
    -DBUILD_MODULE_ApplicationFramework=OFF -DBUILD_MODULE_DataExchange=OFF \
    -DBUILD_MODULE_DETools=OFF -DBUILD_MODULE_Draw=OFF \
    '-DBUILD_ADDITIONAL_TOOLKITS=TKDESTEP TKMesh TKXCAF TKBinXCAF' \
    -DUSE_TCL=OFF -DUSE_TK=OFF -DUSE_FREETYPE=OFF -DUSE_FREEIMAGE=OFF \
    -DUSE_FFMPEG=OFF -DUSE_OPENVR=OFF -DUSE_RAPIDJSON=OFF -DUSE_DRACO=OFF \
    -DUSE_TBB=OFF -DUSE_EIGEN=OFF -DUSE_XLIB=OFF -DUSE_OPENGL=OFF -DUSE_GLES2=OFF \
    -DBUILD_YACCLEX=OFF -DBUILD_SAMPLES_QT=OFF -DBUILD_Inspector=OFF \
    -DBUILD_DOC_Overview=OFF -DINSTALL_TEST_CASES=OFF \
    -DINSTALL_DIR="$kernel_install" -DCMAKE_INSTALL_PREFIX="$kernel_install" \
    -DINSTALL_DIR_LAYOUT=Unix -DINSTALL_DIR_WITH_VERSION=OFF \
    "${platform_args[@]}" 2>&1 | tee "$kernel_logs/configure.log"
}

validate_bridge() {
  [[ -f "$kernel_bridge" ]] || { echo 'Run link first.' >&2; exit 2; }
  python3 - "$task_root" "$kernel_root" "$kernel_suffix" <<'PY'
import collections, datetime, hashlib, json, math, os, pathlib, shutil, struct, subprocess, sys
root, candidate_root = map(pathlib.Path, sys.argv[1:3]); suffix=sys.argv[3]
destination=candidate_root/('valid-fixtures-'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
destination.mkdir(exist_ok=False); (destination/'bin').mkdir()
cli=destination/'bin/stepfast';shutil.copy2(root/'target/release/stepfast',cli)
bridges={}
for label,original in [('development',root/'target/release'/('libstepfast_occt.'+suffix)),('static',candidate_root/('libstepfast_occt.'+suffix))]:
    bridges[label]=destination/'bin'/('libstepfast_'+label+'.'+suffix);shutil.copy2(original,bridges[label])
env=dict(os.environ);resources=candidate_root/'install/share/opencascade/resources'
for variable,relative in [('CSF_SHMessage','SHMessage'),('CSF_XSMessage','XSMessage'),('CSF_StandardDefaults','StdResource'),('CSF_PluginDefaults','StdResource'),('CSF_XCAFDefaults','StdResource'),('CSF_STEPDefaults','XSTEPResource')]:env[variable]=str(resources/relative)
fixtures=[]
for manifest in ['manifest.json','planar-manifest.json']:
    fixtures.extend(x for x in json.loads((root/'fixtures/generated'/manifest).read_text())['fixtures'] if x.get('expect')=='success')
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def colors(path):
    data=path.read_bytes(); vertices=struct.unpack_from('<I',data,8)[0]
    return collections.Counter(tuple(round(v,7) for v in row[6:10]) for row in struct.iter_unpack('<10f',data[88:88+vertices*40]))
results=[];failures=[]
for fixture in fixtures:
    source=root/'fixtures/generated'/fixture['file'];reports={}; meshes={}; errors=[]
    for label,bridge in bridges.items():
        stem=fixture['name']+'-'+label;output=destination/(stem+'.sfmesh');meshes[label]=output
        command=[str(cli),'mesh',str(source),str(output),'--backend','occt','--linear','0.1','--angular','0.3','--threads','1','--properties']
        run=subprocess.run(command,env=dict(env,STEPFAST_OCCT_BRIDGE=str(bridge)),capture_output=True,text=True,timeout=60)
        (destination/(stem+'.stdout')).write_text(run.stdout);(destination/(stem+'.stderr')).write_text(run.stderr)
        try: report=json.loads(run.stdout)
        except ValueError: errors.append(label+': stdout was not JSON');continue
        reports[label]=report
        if run.returncode!=0 or report.get('status')!='complete':errors.append(label+': did not complete')
        elif report['coverage']['faces_total']!=report['coverage']['faces_meshed']:errors.append(label+': incomplete face coverage')
    comparison={'name':fixture['name'],'source_sha256':sha(source),'errors':errors}
    if not errors:
        a,b=reports['development'],reports['static']
        comparison['mesh_sha256']={label:sha(path) for label,path in meshes.items()}
        comparison['mesh_bytes_identical']=comparison['mesh_sha256']['development']==comparison['mesh_sha256']['static']
        for section,keys in [('mesh',['vertices','triangles','degenerate_triangles','zero_normals']),('native',['faces_total','faces_meshed','faces_failed','faces_unique','solids','roots_total','roots_transferred','colored_vertices'])]:
            for key in keys:
                if a[section][key]!=b[section][key]:errors.append(f'{section}.{key} differs: {a[section][key]} vs {b[section][key]}')
        comparison['numeric_deltas']={}
        for section,keys in [('mesh',['surface_area','signed_volume']),('native',['surface_area','volume'])]:
            for key in keys:
                av,bv=a[section][key],b[section][key];comparison['numeric_deltas'][section+'.'+key]=bv-av
                if not math.isclose(av,bv,rel_tol=1e-10,abs_tol=1e-8):errors.append(section+'.'+key+' differs beyond tolerance')
        max_bounds=max(abs(a['mesh']['bounds'][side][i]-b['mesh']['bounds'][side][i]) for side in ['min','max'] for i in range(3))
        comparison['max_bounds_difference_mm']=max_bounds
        if max_bounds>1e-7:errors.append('mesh bounds differ beyond 1e-7 mm')
        ah,bh=colors(meshes['development']),colors(meshes['static'])
        comparison['color_histogram']={str(k):v for k,v in sorted(bh.items())}
        if ah!=bh:errors.append('RGBA color histogram differs')
        reference=fixture.get('reference',{})
        if 'face_instances' in reference and b['native']['faces_total']!=reference['face_instances']:errors.append('static face count differs from fixture reference')
        comparison['counts']={k:b['mesh'][k] for k in ['vertices','triangles']}
        # Ordinary relocation check: importing these valid fixtures should also
        # work without inheriting a developer's OCCT resource environment.
        default_env={k:v for k,v in os.environ.items() if not k.startswith('CSF_') and k!='CASROOT'}
        default_env['STEPFAST_OCCT_BRIDGE']=str(bridges['static'])
        stem=fixture['name']+'-static-default-resources';default_mesh=destination/(stem+'.sfmesh')
        command=[str(cli),'mesh',str(source),str(default_mesh),'--backend','occt','--linear','0.1','--angular','0.3','--threads','1','--properties']
        run=subprocess.run(command,env=default_env,capture_output=True,text=True,timeout=60)
        (destination/(stem+'.stdout')).write_text(run.stdout);(destination/(stem+'.stderr')).write_text(run.stderr)
        try: default_report=json.loads(run.stdout)
        except ValueError: default_report={}
        comparison['without_resource_environment_complete']=run.returncode==0 and default_report.get('status')=='complete'
        comparison['without_resource_environment_same_mesh']=default_mesh.is_file() and sha(default_mesh)==comparison['mesh_sha256']['static']
        if not comparison['without_resource_environment_complete'] or not comparison['without_resource_environment_same_mesh']:errors.append('static import changed without resource environment')
    results.append(comparison)
    if errors:failures.append(fixture['name'])
output={'created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'policy':'Only explicit expect=success generated fixtures; frozen shared CLI, forced OCCT, 0.1 mm/0.3 rad, one thread, exact properties, sfmesh export; no adversarial or malformed cases','cli_sha256':sha(cli),'bridge_sha256':{k:sha(v) for k,v in bridges.items()},'fixtures':results,'failed_fixtures':failures}
(destination/'results.json').write_text(json.dumps(output,indent=2)+'\n')
print(json.dumps({'path':str(destination/'results.json'),'passed':len(results)-len(failures),'failed':failures},indent=2))
sys.exit(bool(failures))
PY
}

build_kernel() {
  [[ -f "$kernel_build/build.ninja" ]] || { echo 'Run configure first.' >&2; exit 2; }
  date -u '+build start %Y-%m-%dT%H:%M:%SZ' | tee -a "$kernel_logs/build-events.log"
  # Upstream only attaches toolkit link dependencies for shared builds.
  local targets=()
  while IFS= read -r name; do targets+=("$name"); done < "$kernel_root/toolkits.txt"
  cmake --build "$kernel_build" --parallel "$kernel_jobs" --target "${targets[@]}" 2>&1 | tee -a "$kernel_logs/build.log"
  cmake --install "$kernel_build" 2>&1 | tee "$kernel_logs/install.log"
  date -u '+build end %Y-%m-%dT%H:%M:%SZ' | tee -a "$kernel_logs/build-events.log"
}

link_bridge() {
  [[ -f "$kernel_install/lib/libTKDESTEP.a" ]] || { echo 'Run build first.' >&2; exit 2; }
  mkdir -p "$kernel_root/native"
  cp "$task_root/native/stepfast.cpp" "$task_root/native/stepfast.h" "$kernel_root/native/"
  python3 - "$kernel_root" <<'PY'
import hashlib,json,pathlib,re,sys
p=pathlib.Path(sys.argv[1]); header=(p/'native/stepfast.h').read_text()
symbols=sorted(set(re.findall(r'\b(sf_[a-z_]+)\s*\(',header)))
(p/'bridge.exports').write_text('\n'.join('_'+s for s in symbols)+'\n')
(p/'bridge.map').write_text('STEPFAST_2 { global: '+'; '.join(symbols)+'; local: *; };\n')
(p/'bridge-source.json').write_text(json.dumps({n:hashlib.sha256((p/'native'/n).read_bytes()).hexdigest() for n in ['stepfast.cpp','stepfast.h']},indent=2)+'\n')
PY
  local archives=()
  # Match dependency initialization order of the original dylib graph. TKernel's
  # RTTI registry must outlive static objects in readers holding type handles.
  while IFS= read -r name; do archives+=("$kernel_install/lib/lib$name.a"); done < "$kernel_root/toolkits-link-order.txt"
  local cxx=${CXX:-c++}
  local include="$kernel_install/include/opencascade"
  local platform_flags=()
  local shared_flags=()
  local system_flags=()
  if [[ "$kernel_os" == Darwin ]]; then
    platform_flags+=(-arch "$(uname -m)" -isysroot "$SDKROOT" -mmacosx-version-min=11.0)
    shared_flags+=(-dynamiclib -Wl,-dead_strip -Wl,-dead_strip_dylibs "-Wl,-exported_symbols_list,$kernel_root/bridge.exports" '-Wl,-install_name,@rpath/libstepfast_occt.dylib')
    system_flags+=(-framework AppKit -framework IOKit -lobjc)
  else
    shared_flags+=(-shared -Wl,--gc-sections "-Wl,--version-script=$kernel_root/bridge.map" -Wl,--start-group)
    system_flags+=(-Wl,--end-group -ldl -lpthread -lm)
  fi
  "$cxx" -std=c++17 -O3 -DNDEBUG -fPIC -fno-fast-math -DOCCT_NO_PLUGINS "${platform_flags[@]}" \
    -Wno-deprecated-declarations -I "$include" "$kernel_root/native/stepfast.cpp" \
    "${shared_flags[@]}" "${archives[@]}" "${system_flags[@]}" \
    -o "$kernel_bridge" 2>&1 | tee "$kernel_logs/bridge-link.log"
  if [[ "$kernel_os" == Darwin ]]; then
    otool -L "$kernel_bridge" | tee "$kernel_logs/bridge-dependencies.txt"
    nm -gU "$kernel_bridge" > "$kernel_logs/bridge-exports.txt"
  else
    ldd "$kernel_bridge" | tee "$kernel_logs/bridge-dependencies.txt"
    nm -D --defined-only "$kernel_bridge" > "$kernel_logs/bridge-exports.txt"
  fi
  ls -lh "$kernel_bridge"
  cp "$kernel_source/LICENSE_LGPL_21.txt" "$kernel_source/OCCT_LGPL_EXCEPTION.txt" "$kernel_root/"
}

measure_bridge() {
  [[ -f "$kernel_bridge" ]] || { echo 'Run link first.' >&2; exit 2; }
  python3 - "$task_root" "$kernel_root" "$kernel_suffix" <<'PY'
import datetime, hashlib, json, os, pathlib, platform, shutil, statistics, sys
root, candidate_root = map(pathlib.Path, sys.argv[1:3])
suffix = sys.argv[3]
sys.path.insert(0, str(root/'bench'))
from run_foxtrot import run_measured
destination = candidate_root/('measurement-'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
destination.mkdir(exist_ok=False)
(destination/'bin').mkdir()
cli=destination/'bin/stepfast'
shutil.copy2(root/'target/release/stepfast', cli)
bridges={}
development=pathlib.Path(os.environ.get('STEPFAST_STATIC_BASELINE_BRIDGE',str(root/'target/release'/('libstepfast_occt.'+suffix))))
for label, original in [('development',development),('static',candidate_root/('libstepfast_occt.'+suffix))]:
    bridges[label]=destination/'bin'/('libstepfast_'+label+'.'+suffix)
    shutil.copy2(original,bridges[label])
source=root/'fixtures/generated/box.step'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
env=dict(os.environ)
resources=candidate_root/'install/share/opencascade/resources'
for variable,relative in [('CSF_SHMessage','SHMessage'),('CSF_XSMessage','XSMessage'),('CSF_StandardDefaults','StdResource'),('CSF_PluginDefaults','StdResource'),('CSF_XCAFDefaults','StdResource'),('CSF_STEPDefaults','XSTEPResource')]:
    env[variable]=str(resources/relative)
runs=[]
for iteration in range(16):
    # First pair is warm-up only. Subsequent pairs reverse ordering each time.
    labels=['development','static'] if iteration%2==0 else ['static','development']
    for label in labels:
        stem=f'{iteration:02d}-{label}'
        child_env=dict(env,STEPFAST_OCCT_BRIDGE=str(bridges[label]))
        command=[str(cli),'mesh',str(source),'--backend','occt','--linear','0.1','--angular','0.3','--threads','1']
        code,timed_out,wall,usage=run_measured(command,destination/(stem+'.stdout'),destination/(stem+'.stderr'),child_env,60)
        report=json.loads((destination/(stem+'.stdout')).read_text())
        assert code==0 and not timed_out and report['status']=='complete', (label,code,report)
        assert report['coverage']['faces_total']==report['coverage']['faces_meshed']==6
        assert report['mesh']['triangles']==12 and abs(report['mesh']['signed_volume']-6000)<1e-6
        runs.append({'label':label,'iteration':iteration,'warmup':iteration==0,'wall_ms':wall*1000,'usage':usage,'report':report})
summary={}
for label in bridges:
    selected=[r for r in runs if r['label']==label and not r['warmup']]
    summary[label]={}
    for metric,fn in [('process_wall_ms',lambda r:r['wall_ms']),('kernel_load_ms',lambda r:r['report']['timings_ms']['kernel_load']),('ready_ms',lambda r:r['report']['timings_ms']['load_to_validated_mesh']),('peak_rss_bytes',lambda r:r['usage']['peak_rss_bytes'])]:
        values=[fn(r) for r in selected]
        summary[label][metric]={'median':statistics.median(values),'min':min(values),'max':max(values)}
output={'created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'policy':'16 paired fresh processes per bridge; pair 0 warm-up excluded, 15 measured, alternating order; filesystem/dyld caches warm, no cold-cache claim; same frozen CLI and identical valid box/settings; exact-child wait4 RSS; no export/properties','platform':platform.platform(),'source':str(source),'source_sha256':sha(source),'cli_sha256':sha(cli),'bridge_sha256':{k:sha(v) for k,v in bridges.items()},'bridge_bytes':{k:v.stat().st_size for k,v in bridges.items()},'summary':summary,'runs':runs}
(destination/'results.json').write_text(json.dumps(output,indent=2)+'\n')
print(json.dumps({'path':str(destination/'results.json'),'summary':summary},indent=2))
PY
}

smoke_bridge() {
  [[ -f "$kernel_bridge" ]] || { echo 'Run link first.' >&2; exit 2; }
  export STEPFAST_OCCT_BRIDGE="$kernel_bridge"
  local resources="$kernel_install/share/opencascade/resources"
  export CSF_SHMessage="$resources/SHMessage" CSF_XSMessage="$resources/XSMessage"
  export CSF_StandardDefaults="$resources/StdResource" CSF_PluginDefaults="$resources/StdResource"
  export CSF_XCAFDefaults="$resources/StdResource" CSF_STEPDefaults="$resources/XSTEPResource"
  "$task_root/target/release/stepfast" mesh "$task_root/fixtures/generated/box.step" --backend occt --properties > "$kernel_logs/smoke-box.json"
  "$task_root/target/release/stepfast" mesh "$task_root/fixtures/generated/assembly_colors.step" --backend occt --properties > "$kernel_logs/smoke-assembly.json"
  python3 - "$kernel_logs" <<'PY'
import json,pathlib,sys
p=pathlib.Path(sys.argv[1]); box=json.loads((p/'smoke-box.json').read_text()); assembly=json.loads((p/'smoke-assembly.json').read_text())
assert box['status']=='complete' and box['coverage']['faces_total']==6
assert abs(box['native']['volume']-6000)<1e-6
assert assembly['status']=='complete' and assembly['coverage']['faces_total']==15
assert assembly['native']['colored_vertices']==assembly['mesh']['vertices']
print('PASS static bridge smoke: box geometry/properties and placed colored assembly')
PY
}

case "$kernel_stage" in
  configure) configure_kernel;;
  build) build_kernel;;
  link) link_bridge;;
  smoke) smoke_bridge;;
  validate) validate_bridge;;
  measure) measure_bridge;;
  all) configure_kernel; build_kernel; link_bridge; smoke_bridge;;
  *) echo "Unknown stage: $kernel_stage" >&2; exit 2;;
esac
