#!/usr/bin/env bash
# Build the exact published fit_31 sources with GNU Octave/Linux.
# Usage: bash code/build_fit31_octave.sh [BASE] [--check-only]
# BASE defaults to the parent of this script's folder. The same script also
# recognises the original job layout BASE/runtime + BASE/package/HMC_FullCar_fit31.
# Existing MEX files are preserved; build in a fresh source copy instead.
set -euo pipefail
FIT31_SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
FIT31_BASE="$(dirname -- "$FIT31_SCRIPT_DIR")"
FIT31_CHECK_ONLY=0
FIT31_BASE_SEEN=0
for FIT31_ARGUMENT in "$@"; do
    if [[ "$FIT31_ARGUMENT" == --check-only ]]; then
        FIT31_CHECK_ONLY=1
    elif [[ "$FIT31_BASE_SEEN" == 0 ]]; then
        FIT31_BASE="$FIT31_ARGUMENT"
        FIT31_BASE_SEEN=1
    else
        printf 'Usage: bash build_fit31_octave.sh [BASE] [--check-only]\n' >&2
        exit 2
    fi
done
FIT31_BASE="$(cd -- "$FIT31_BASE" && pwd)"
if [[ -f "$FIT31_BASE/model/shared_vehicle_model.mat" ]]; then
    FIT31_LAYOUT=published
    FIT31_MODEL_DIR="$FIT31_BASE/model"
    FIT31_KERNEL="$FIT31_MODEL_DIR/kernel"
    FIT31_BUILD_DIR="$FIT31_BASE/runtime_build"
else
    FIT31_LAYOUT=archived_job
    FIT31_MODEL_DIR="$FIT31_BASE/package/HMC_FullCar_fit31/improvement/shared_fullcar/fit_31"
    FIT31_KERNEL="$FIT31_BASE/runtime/kernel"
    FIT31_BUILD_DIR="$FIT31_BASE/runtime"
fi
export FIT31_BASE FIT31_LAYOUT FIT31_MODEL_DIR FIT31_KERNEL FIT31_BUILD_DIR
mkdir -p -- "$FIT31_BUILD_DIR"

# These hashes name the original frozen files, independent of mutable paths.
python3 - <<'PY'
from pathlib import Path
import datetime, hashlib, json, os
model = Path(os.environ['FIT31_MODEL_DIR'])
kernel = Path(os.environ['FIT31_KERNEL'])
expected = {
 'model/shared_vehicle_model.mat':'9153538599aaa25dbedbef6cb8d1e3c1fc09f33bb34a33656c5836563f6e6f20',
 'model/calibrated_contexts.mat':'7ebe6b098fb00a7b6df95c96cd171d854bf8027fccc5c676fc3c02fa5d94e2fb',
 'model/candidate_frozen.json':'2c36f8040fa80d71cb8334f72760a0b14e4e55a942f84c852f8761bb6b454cee',
 'model/shared_context_proof.json':'1f194c00a9f9a5757954b97644507bfd261795e35c2ace69e0f8425dd34aefc5',
 'model/kernel/HMC_FullCar_Revised.m':'3eb2d3c387a09d9cfff6f5129c35cefa80d6fda883ac072ca348d42c7c178166',
 'model/kernel/hmc_native_run.m':'2b2a535f0f057426f251312f9695a5b1772487f63fff834a5229268270519ab4',
 'model/kernel/hmc_mex.cpp':'35441dad8d4e2dffe91e103b981aecc1891a089f7200c2bd07745b5bda86482f',
 'model/kernel/hmc_apply_calibration.m':'a4dc652de68dcd5c46347d45f613156a60279b9ee5244c5fffeb2b01c0bf38b1',
 'model/kernel/hmc_native.cpp':'f80c0cd116a67c173cd9b5f0a3b52780f0ed1e5498edeb132eada4a2a41d3dc9',
 'model/kernel/tire_fields.inc':'5369757e197fa34bee547bffa1641cf7157607c73ac21b3892f468ccfa323651',
 'model/kernel/stable_region/code/reference_handling.m':'88faddf69c816300e65314fc93ed92f1f46c040be00fbd04cfd53bd3982b438f',
 'model/kernel/stable_region/code/hmc_region_mex.cpp':'f1296e265e9cb0d92eedbde861bfde9690a3d68db17a0ba8a240c51c1b4aed61',
 'model/kernel/stable_region/code/stable_region_sha256.m':'bf3b6fc00e1594ff860b8939ee448ae05e004c5f20bbc696b209de726636e11a',
}
observed = {}
for relative, pinned in expected.items():
    rel = Path(relative)
    path = kernel / rel.relative_to('model/kernel') if relative.startswith('model/kernel/') else model / rel.relative_to('model')
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != pinned:
        raise SystemExit('Frozen fit_31 file SHA-256 mismatch: ' + relative)
    observed[relative] = {'path': str(path), 'sha256': digest}
report = {'status':'PASS', 'layout':os.environ['FIT31_LAYOUT'], 'checked_at_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(), 'files':observed}
(Path(os.environ['FIT31_BUILD_DIR'])/'portable_source_check.json').write_text(json.dumps(report,indent=2)+'\n')
print('fit_31 frozen source check: 13/13 exact hashes PASS ('+os.environ['FIT31_LAYOUT']+').')
PY
if [[ "$FIT31_CHECK_ONLY" == 1 ]]; then
    exit 0
fi
[[ "$(uname -s)" == Linux ]] || { printf 'This recipe requires GNU Octave on Linux.\n' >&2; exit 2; }
command -v mkoctfile >/dev/null || { printf 'mkoctfile is required.\n' >&2; exit 2; }
FIT31_NATIVE="$FIT31_KERNEL/hmc_mex.mex"
FIT31_REGION="$FIT31_KERNEL/stable_region/code/hmc_region_mex.mex"
if [[ -e "$FIT31_NATIVE" || -e "$FIT31_REGION" ]]; then
    printf 'Existing MEX files were preserved. Use a fresh source copy to rebuild.\n' >&2
    exit 2
fi
FIT31_TEMP="$(mktemp -d "$FIT31_BUILD_DIR/.fit31-build.XXXXXX")"
trap 'rm -rf -- "$FIT31_TEMP"' EXIT
FIT31_CXX_BASE="$(mkoctfile -p CXXFLAGS)"
FIT31_LD_BASE="$(mkoctfile -p LDFLAGS)"
export CXXFLAGS="$FIT31_CXX_BASE -std=c++17 -O2 -fwrapv -DNDEBUG -fopenmp"
export LDFLAGS="$FIT31_LD_BASE -fopenmp"
printf '%s\n' "$CXXFLAGS" > "$FIT31_BUILD_DIR/compiler_cxxflags.txt"
printf '%s\n' "$LDFLAGS" > "$FIT31_BUILD_DIR/compiler_ldflags.txt"
mkoctfile --version > "$FIT31_BUILD_DIR/compiler_version.txt"
FIT31_COMPILER="$(mkoctfile -p CXX)"
printf '%s\n' "$FIT31_COMPILER" > "$FIT31_BUILD_DIR/compiler_executable.txt"
"$FIT31_COMPILER" --version > "$FIT31_BUILD_DIR/actual_compiler_version.txt"
mkoctfile --mex "-I$FIT31_KERNEL" "$FIT31_KERNEL/hmc_mex.cpp" -o "$FIT31_TEMP/hmc_mex.mex"
mkoctfile --mex "-I$FIT31_KERNEL" "$FIT31_KERNEL/stable_region/code/hmc_region_mex.cpp" -o "$FIT31_TEMP/hmc_region_mex.mex"
mv -n -- "$FIT31_TEMP/hmc_mex.mex" "$FIT31_NATIVE"
mv -n -- "$FIT31_TEMP/hmc_region_mex.mex" "$FIT31_REGION"
python3 - <<'PY'
from pathlib import Path
import datetime, hashlib, json, os
directory=Path(os.environ['FIT31_BUILD_DIR'])
source=json.loads((directory/'portable_source_check.json').read_text())
for item in source['files'].values():
    assert hashlib.sha256(Path(item['path']).read_bytes()).hexdigest()==item['sha256'], 'Frozen source changed while compiling.'
kernel=Path(os.environ['FIT31_KERNEL'])
binaries=[kernel/'hmc_mex.mex',kernel/'stable_region/code/hmc_region_mex.mex']
report={'status':'BUILD_COMPLETE_NOT_NUMERICALLY_REVALIDATED','recorded_at_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'layout':os.environ['FIT31_LAYOUT'],'source_check':source,'compiler':(directory/'actual_compiler_version.txt').read_text().splitlines()[0],'cxxflags':(directory/'compiler_cxxflags.txt').read_text().strip(),'ldflags':(directory/'compiler_ldflags.txt').read_text().strip(),'binaries':[{'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'bytes':p.stat().st_size} for p in binaries],'physics_source_changed':False}
(directory/'portable_build_provenance.json').write_text(json.dumps(report,indent=2)+'\n')
print('Built unchanged fit_31 MEX sources. Read portable_build_provenance.json; numerical validation remains a separate check.')
PY
