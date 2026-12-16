#!/usr/bin/env python3
"""Publish only audited fit_31 negative cases to the dedicated Git branch.

No argument is a read-only preflight. Add --execute to stage/commit/push.
The computation supervisor must treat exit 2 as a publication error, preserve
the running calculation, and retry this publisher at the next checkpoint.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import subprocess
import sys
from dataclasses import dataclass
from urllib.parse import urlsplit


TASK = Path('/workspace/work/fit31_negative_1200')
WORKTREE = Path('/workspace/work/suspension_fit31_negative_1200')
PREFIX = 'stable_region/fit31_negative_1200'
BRANCH = 'stable-region-fit31-negative-1200'
REMOTE_URL = 'https://github.com/yodagil/suspension_pro'
ARCHIVE_SHA = 'dba8690a0ecd298c863b62c680e0c8a1503d45d5a54f326c47e5cb30498a2c8b'
SHARED_MODEL_SHA = '9153538599aaa25dbedbef6cb8d1e3c1fc09f33bb34a33656c5836563f6e6f20'
HEX = re.compile(r'^[0-9a-fA-F]{64}$')
CASE_FILE = re.compile(r'^case_(\d{4})(?:_(?:5s|10s))?\.(?:mat|png|json)$')
VOLATILE_NAMES = {
    'runner_state.json', 'watch_state.json', 'publication_state.json',
    'last_check.json', 'auto_resume_last_check.json',
}


class PublicationError(RuntimeError):
    pass


@dataclass(frozen=True)
class Config:
    task: Path = TASK
    worktree: Path = WORKTREE
    prefix: str = PREFIX
    branch: str = BRANCH
    remote_url: str = REMOTE_URL
    allow_local_test_remote: bool = False

    @property
    def result_root(self) -> Path:
        return self.worktree / self.prefix

    @property
    def state_file(self) -> Path:
        return self.task / 'publication_state.json'


def utc_now() -> str:
    return dt.datetime.now(dt.timezone.utc).isoformat()


def sha256(path: Path) -> str:
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def load_json(path: Path):
    try:
        return json.loads(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError) as exc:
        raise PublicationError(f'Cannot read required JSON: {path.name}: {exc}') from exc


def redacted(text: str) -> str:
    # Git output must not disclose a credential that may appear in a URL.
    text = re.sub(r'(https?://)[^\s/@]+@', r'\1[redacted]@', text)
    text = re.sub(r'(?i)(authorization:\s*(?:bearer|basic)\s+)\S+', r'\1[redacted]', text)
    return text[-5000:]


def canonical_remote(value: str, allow_local: bool = False):
    value = value.strip()
    if value.startswith('git@github.com:'):
        return ('github.com', value.split(':', 1)[1].removesuffix('.git').strip('/').lower())
    parsed = urlsplit(value)
    if parsed.scheme in ('https', 'ssh') and parsed.hostname:
        return (parsed.hostname.lower(), parsed.path.removesuffix('.git').strip('/').lower())
    if allow_local and (not parsed.scheme or parsed.scheme == 'file'):
        return ('local-test-only', str(Path(parsed.path if parsed.scheme else value).resolve()))
    raise PublicationError('The Git remote is not an approved repository transport.')


class Publisher:
    def __init__(self, config: Config):
        self.c = config
        self.command_log = []
        self.verified_files: dict[str, str] = {}
        self.current_receipts: dict[str, dict] = {}
        self.cache_head_matches = False
        self.changed_paths: set[str] = set()
        self.previous = {}
        self.finalization_evidence = {'finalization_verified': False}
        if config.state_file.is_file():
            try:
                self.previous = load_json(config.state_file)
            except PublicationError:
                # Missing/corrupt cache cannot waive any publication check.
                self.previous = {}

    def git(self, *args: str, timeout: int = 120, binary: bool = False):
        command = ['git', *args]
        try:
            p = subprocess.run(command, cwd=self.c.worktree,
                               capture_output=True, text=not binary, timeout=timeout)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise PublicationError(f'Git {args[0]} failed: {type(exc).__name__}.') from exc
        self.command_log.append({'operation': args[0], 'exit_code': p.returncode})
        if p.returncode:
            error = p.stderr.decode(errors='replace') if binary else p.stderr
            raise PublicationError(f'Git {args[0]} failed ({p.returncode}): {redacted(error)}')
        return p.stdout

    def scoped(self, path: str) -> bool:
        return path == self.c.prefix or path.startswith(self.c.prefix + '/')

    def staged(self) -> list[str]:
        output = self.git('diff', '--cached', '--name-only', '--no-renames', '-z')
        return [p for p in output.split('\0') if p]

    def check_repository(self):
        if Path(self.git('rev-parse', '--show-toplevel').strip()).resolve() != self.c.worktree.resolve():
            raise PublicationError('The configured working tree identity does not match Git.')
        if self.git('symbolic-ref', '--quiet', '--short', 'HEAD').strip() != self.c.branch:
            raise PublicationError('Refusing publication from a different or detached branch.')
        observed = canonical_remote(self.git('remote', 'get-url', 'origin'), self.c.allow_local_test_remote)
        expected = canonical_remote(self.c.remote_url, self.c.allow_local_test_remote)
        if observed != expected:
            raise PublicationError('The origin repository differs from the authorized repository.')
        outside = [p for p in self.staged() if not self.scoped(p)]
        if outside:
            raise PublicationError('Staged changes outside the dedicated fit_31 folder: ' + ', '.join(outside[:8]))
        head = self.git('rev-parse', 'HEAD').strip()
        self.cache_head_matches = (self.previous.get('status') == 'published'
                                   and self.previous.get('commit') == head)
        changed = self.git('diff', '--name-only', '--no-renames', '-z', 'HEAD', '--', self.c.prefix)
        self.changed_paths = {p[len(self.c.prefix) + 1:] for p in changed.split('\0')
                              if p.startswith(self.c.prefix + '/')}

    def file_path(self, relative: str) -> Path:
        if not isinstance(relative, str) or not relative or '\\' in relative:
            raise PublicationError('Artifact paths must be nonempty project-relative POSIX paths.')
        rel = PurePosixPath(relative)
        if rel.is_absolute() or '..' in rel.parts or re.match(r'^[A-Za-z]:', relative):
            raise PublicationError('An artifact path escapes the result folder.')
        path = self.c.result_root / relative
        if path.is_symlink() or not path.is_file():
            raise PublicationError(f'Required artifact is absent or a symlink: {relative}')
        if not path.resolve().is_relative_to(self.c.result_root.resolve()):
            raise PublicationError('An artifact resolves outside the result folder.')
        return path

    def check_file(self, relative: str, expected_sha: str, expected_bytes=None) -> str:
        if not isinstance(expected_sha, str) or not HEX.fullmatch(expected_sha):
            raise PublicationError(f'Invalid artifact SHA-256: {relative}')
        p = self.file_path(relative)
        if expected_bytes is not None and p.stat().st_size != int(expected_bytes):
            raise PublicationError(f'Artifact byte count changed: {relative}')
        observed = sha256(p)
        if observed.lower() != expected_sha.lower():
            raise PublicationError(f'Artifact SHA-256 changed: {relative}')
        self.verified_files[relative] = observed
        return observed

    def check_model(self):
        manifest = load_json(self.file_path('model/source_manifest.json'))
        self.verified_files['model/source_manifest.json'] = sha256(self.file_path('model/source_manifest.json'))
        if manifest.get('model_id') != 'fit_31' or manifest.get('source_archive_sha256') != ARCHIVE_SHA:
            raise PublicationError('The frozen model manifest belongs to another model/archive.')
        files = manifest.get('files')
        if not isinstance(files, dict) or not files:
            raise PublicationError('The frozen model manifest contains no source checksums.')
        for rel, meta in files.items():
            if not rel.startswith('model/') or not isinstance(meta, dict):
                raise PublicationError('Invalid frozen source entry.')
            self.check_file(rel, meta.get('sha256'), meta.get('bytes'))
        if self.verified_files.get('model/shared_vehicle_model.mat') != SHARED_MODEL_SHA:
            raise PublicationError('The canonical shared physical parameter file changed.')
        runtime = load_json(self.c.task / 'runtime/runtime_validation.json')
        if runtime.get('status') != 'PASS' or runtime.get('source_code_changed') is not False \
                or runtime.get('calibration_applied_again') is not False \
                or runtime.get('frozen_D_sha256') != SHARED_MODEL_SHA:
            raise PublicationError('The identical-kernel runtime validation has not passed.')
        for key in ('native_mex_sha256', 'region_mex_sha256'):
            if not HEX.fullmatch(str(runtime.get(key, ''))):
                raise PublicationError('Actual platform binary hashes are missing from runtime validation.')
        self.runtime = runtime

    def verify_receipt(self, path: Path) -> dict:
        receipt = load_json(path)
        job = receipt.get('job_id')
        if receipt.get('schema') != 'fit31_case_artifact_receipt_v1' \
                or receipt.get('status') != 'PASS' or receipt.get('model_id') != 'fit_31' \
                or not isinstance(job, int) or isinstance(job, bool) or not 1 <= job <= 1200 \
                or path.name != f'case_{job:04d}.json':
            raise PublicationError(f'Invalid or incomplete artifact receipt: {path.name}')
        auditor = self.c.task / 'artifacts_code/fit31_artifacts.py'
        if not auditor.is_file() or receipt.get('audit_source_sha256') != sha256(auditor):
            raise PublicationError(f'Case {job} was not audited by the current frozen artifact checker.')
        summary = receipt.get('summary', {})
        angle = summary.get('steer_target_deg', summary.get('command_steer_deg'))
        if not isinstance(angle, (int, float)) or not math.isfinite(angle) \
                or not any(math.isclose(angle, -0.5 * i, abs_tol=1e-12) for i in range(1, 9)):
            raise PublicationError(f'Case {job} is not an authorized strictly negative steering condition.')
        if summary.get('package_archive_sha256') != ARCHIVE_SHA \
                or summary.get('frozen_shared_model_sha256') != SHARED_MODEL_SHA \
                or summary.get('native_binary_sha256') != self.runtime['region_mex_sha256']:
            raise PublicationError(f'Case {job} has stale model, source archive, or actual runtime signatures.')
        for key in ('context_sha256', 'batch_signature'):
            if not HEX.fullmatch(str(summary.get(key, ''))):
                raise PublicationError(f'Case {job} lacks {key}.')
        mat = receipt.get('source_mat', {})
        if mat.get('path') != f'regions/case_{job:04d}.mat':
            raise PublicationError(f'Case {job} MAT path differs from its identity.')
        self.check_file(mat['path'], mat.get('sha256'), mat.get('bytes'))
        if summary.get('source_sha256') != mat['sha256']:
            raise PublicationError(f'Case {job} receipt and summary bind different MAT files.')
        images = receipt.get('images')
        if not isinstance(images, list) or not images:
            raise PublicationError(f'Case {job} lacks actual rendered images.')
        horizons = set()
        artifact_paths = {mat['path']}
        for image in images:
            rel, side = image.get('path'), image.get('sidecar')
            for name in (rel, side):
                if not isinstance(name, str) or not name.startswith('images/'):
                    raise PublicationError(f'Case {job} image/sidecar path is invalid.')
                match = CASE_FILE.fullmatch(PurePosixPath(name).name)
                if not match or int(match.group(1)) != job:
                    raise PublicationError(f'Case {job} image/sidecar has a different case identity.')
            self.check_file(rel, image.get('sha256'))
            self.check_file(side, image.get('sidecar_sha256'))
            sidecar = load_json(self.file_path(side))
            if sidecar.get('source_mat_sha256') != mat['sha256']:
                raise PublicationError(f'Case {job} image provenance is not bound to its MAT.')
            if 'image_sha256' in sidecar and sidecar['image_sha256'] != image['sha256']:
                raise PublicationError(f'Case {job} sidecar binds a different image.')
            h = image.get('horizons_s')
            if not isinstance(h, list) or any(x not in (5, 10) for x in h):
                raise PublicationError(f'Case {job} image horizon metadata is invalid.')
            horizons.update(h)
            artifact_paths.update((rel, side))
        if horizons != {5, 10}:
            raise PublicationError(f'Case {job} images do not show both 5 s and 10 s horizons.')
        return {'job_id': job, 'receipt_sha256': sha256(path),
                'paths': sorted(artifact_paths), 'mat_sha256': mat['sha256'],
                'auditor_sha256': receipt['audit_source_sha256'],
                'native_binary_sha256': summary['native_binary_sha256'],
                'file_stats': {rel: {'bytes': self.file_path(rel).stat().st_size,
                                    'mtime_ns': self.file_path(rel).stat().st_mtime_ns}
                               for rel in artifact_paths},
                'artifact_sha256': {rel: self.verified_files[rel] for rel in artifact_paths}}

    def cached_receipt(self, path: Path):
        """Reuse only evidence whose exact prior Git commit and file stats persist.

        Prior successful publication verified these exact Git blobs. A changed
        HEAD, receipt, Git diff, size, timestamp, symlink, or missing file falls
        back to a full SHA check. Thus per-case publication does not reread and
        inflate every earlier MAT/PNG on every later case.
        """
        if not self.cache_head_matches:
            return None
        match = re.fullmatch(r'case_(\d{4})\.json', path.name)
        if not match:
            return None
        old = self.previous.get('published_cases', {}).get(str(int(match.group(1))))
        if not isinstance(old, dict) or old.get('receipt_sha256') != sha256(path):
            return None
        auditor = self.c.task / 'artifacts_code/fit31_artifacts.py'
        if not auditor.is_file() or old.get('auditor_sha256') != sha256(auditor) \
                or old.get('native_binary_sha256') != self.runtime['region_mex_sha256']:
            return None
        paths, stats = old.get('paths'), old.get('file_stats')
        if not isinstance(paths, list) or not paths or not isinstance(stats, dict):
            return None
        for rel in paths:
            if rel in self.changed_paths or rel not in stats:
                return None
            p = self.file_path(rel)
            observed = p.stat()
            if observed.st_size != stats[rel].get('bytes') or observed.st_mtime_ns != stats[rel].get('mtime_ns'):
                return None
        return old

    def collect_receipts(self, requested_case: int | None):
        directory = self.c.task / 'validated'
        for path in sorted(directory.glob('case_*.json')) if directory.is_dir() else []:
            entry = self.cached_receipt(path) or self.verify_receipt(path)
            key = str(entry['job_id'])
            if key in self.current_receipts:
                raise PublicationError('Duplicate case receipt identity.')
            self.current_receipts[key] = entry
        if requested_case is not None and str(requested_case) not in self.current_receipts:
            raise PublicationError(f'Case {requested_case} has no complete validated artifact receipt.')

    def check_finalization(self, required=False):
        """Bind a complete local scientific seal to the exact publication bytes.

        The artifact finalizer owns numerical MAT rereading. Here its seal is
        accepted only with all 1,200 freshly hashed case artifacts, matching
        receipts, exact condition coverage, and the sealed aggregate/QC files.
        A partial batch can publish normally without any finalization claim.
        """
        seal_path = self.c.result_root / 'finalization.json'
        if not seal_path.exists():
            if required:
                raise PublicationError('The complete local finalization seal is absent.')
            return
        seal = load_json(self.file_path('finalization.json'))
        if seal.get('status') != 'local_complete' or seal.get('model_id') != 'fit_31' \
                or seal.get('completed') != 1200 or seal.get('total') != 1200 \
                or seal.get('zero_steer_cases') != 0 or seal.get('failed') != 0 \
                or seal.get('not_run') != 0 or seal.get('all_arrays_reread_equal') is not True \
                or seal.get('actual_carsim_executed_by_this_batch') is not False:
            raise PublicationError('The finalization seal does not prove exactly 1,200 completed negative cases.')
        try:
            if int(seal.get('success', -1)) + int(seal.get('empty', -1)) != 1200:
                raise ValueError('Wrong classified case count')
        except (TypeError, ValueError) as exc:
            raise PublicationError('The finalization success/empty counts are inconsistent.') from exc
        expected_ids = set(range(1, 1201))
        if {int(x) for x in self.current_receipts} != expected_ids:
            raise PublicationError('Final publication requires every case receipt 1..1200 exactly once.')
        sealed_files = (
            ('aggregate_file', 'aggregate_sha256', 'fit31_negative_1200_LUT.mat'),
            ('qc_csv', 'qc_csv_sha256', 'summary.csv'),
            ('manifest_file', 'manifest_sha256', 'input_manifest.json'),
        )
        for name_key, sha_key, filename in sealed_files:
            if seal.get(name_key) != filename:
                raise PublicationError(f'The finalization seal names an unexpected file: {name_key}')
            self.check_file(filename, seal.get(sha_key))
        manifest = load_json(self.file_path('input_manifest.json'))
        if manifest.get('schema') != 'fit31_negative_1200_input_manifest_v1' \
                or manifest.get('model_id') != 'fit_31' or manifest.get('total') != 1200 \
                or manifest.get('zero_steer_cases') != 0 \
                or manifest.get('exact_per_case_axes_preserved') is not True \
                or manifest.get('actual_carsim_executed_by_this_batch') is not False:
            raise PublicationError('The final input manifest has inconsistent identity, coverage, or axes policy.')
        rows = manifest.get('cases')
        if not isinstance(rows, list) or len(rows) != 1200:
            raise PublicationError('The final input manifest does not contain 1,200 cases.')
        manifest_cases = {}
        for row in rows:
            job = row.get('job_id') if isinstance(row, dict) else None
            if not isinstance(job, int) or isinstance(job, bool) or job not in expected_ids or job in manifest_cases:
                raise PublicationError('The final input manifest has missing/duplicate/invalid case IDs.')
            manifest_cases[job] = row
        summaries, batch_signatures = {}, set()
        for job in range(1, 1201):
            # Never use the ordinary per-case cache for final completion proof.
            receipt_path = self.c.task / f'validated/case_{job:04d}.json'
            entry = self.verify_receipt(receipt_path)
            self.current_receipts[str(job)] = entry
            receipt = load_json(receipt_path)
            summary, row = receipt['summary'], manifest_cases[job]
            summaries[job] = summary
            batch_signatures.add(summary['batch_signature'])
            expected = {'region_file': receipt['source_mat']['path'],
                        'region_sha256': receipt['source_mat']['sha256']}
            image = next((im for im in receipt['images'] if set(im['horizons_s']) == {5, 10}), None)
            if image is None:
                raise PublicationError(f'Final case {job} lacks a composite 5 s/10 s image.')
            expected.update(image_file=image['path'], image_sha256=image['sha256'],
                            sidecar_file=image['sidecar'], sidecar_sha256=image['sidecar_sha256'])
            for key in ('grid_vc_sha256', 'grid_r_sha256'):
                value = summary.get(key)
                if not HEX.fullmatch(str(value or '')):
                    raise PublicationError(f'Final case {job} lacks an exact grid checksum.')
                expected[key] = value
            if any(row.get(key) != value for key, value in expected.items()):
                raise PublicationError(f'Final manifest case {job} does not match its fresh artifact receipt.')
            wear, rem = divmod(job - 1, 240)
            speed, rem = divmod(rem, 40)
            mu, angle = divmod(rem, 8)
            conditions = {'job_id': job, 'wear_case_id': wear + 1,
                          'speed_kmh': 50 + speed * 10, 'mu': .5 + mu * .1,
                          'steer_target_deg': -.5 * (angle + 1)}
            for key, value in conditions.items():
                observed = summary.get(key)
                if not isinstance(observed, (int, float)) or isinstance(observed, bool) \
                        or not math.isclose(observed, value, abs_tol=1e-12):
                    raise PublicationError(f'Final case {job} differs from the authorized condition grid: {key}')
        bindings = manifest.get('shared_bindings', {})
        expected_bindings = {'frozen_shared_model_sha256': SHARED_MODEL_SHA,
                             'native_binary_sha256': self.runtime['region_mex_sha256'],
                             'package_archive_sha256': ARCHIVE_SHA}
        if len(batch_signatures) != 1:
            raise PublicationError('The final receipts span different batch signatures.')
        expected_bindings['batch_signature'] = next(iter(batch_signatures))
        if any(bindings.get(key) != value for key, value in expected_bindings.items()):
            raise PublicationError('The final manifest shared source/binary/batch bindings differ from receipts.')
        with self.file_path('summary.csv').open(newline='', encoding='utf-8-sig') as stream:
            qc_rows = list(csv.DictReader(stream))
        if len(qc_rows) != 1200:
            raise PublicationError('The sealed QC CSV does not contain 1,200 cases.')
        seen = set()
        for row in qc_rows:
            try:
                job = int(row['job_id'])
                if job not in expected_ids or job in seen:
                    raise ValueError('Duplicate or invalid case')
                seen.add(job)
                summary = summaries[job]
                for key in ('wear_case_id', 'speed_kmh', 'mu', 'steer_target_deg'):
                    if not math.isclose(float(row[key]), summary[key], abs_tol=1e-12):
                        raise ValueError(f'Condition differs: {key}')
                for key in ('source_sha256', 'frozen_shared_model_sha256', 'native_binary_sha256',
                            'context_sha256', 'batch_signature', 'package_archive_sha256'):
                    if row.get(key) != summary[key]:
                        raise ValueError(f'Source binding differs: {key}')
            except (KeyError, TypeError, ValueError) as exc:
                raise PublicationError('The sealed QC CSV differs from the current case receipts.') from exc
        self.verified_files['finalization.json'] = sha256(seal_path)
        self.finalization_evidence = {
            'finalization_verified': True,
            'finalization_sha256': self.verified_files['finalization.json'],
            **{sha_key: seal[sha_key] for _, sha_key, _ in sealed_files},
        }

    def remote_commit(self):
        line = self.git('ls-remote', '--exit-code', 'origin',
                        f'refs/heads/{self.c.branch}', timeout=90).strip()
        return line.split()[0] if line else ''

    def verify_committed_blobs(self, commit):
        for rel, expected in self.verified_files.items():
            payload = self.git('show', f'{commit}:{self.c.prefix}/{rel}', binary=True)
            if hashlib.sha256(payload).hexdigest() != expected:
                raise PublicationError(f'Committed artifact bytes differ from verified evidence: {rel}')

    def verify_completed(self):
        """Fresh completion proof; no staging, commit, push, or state writes."""
        state = {'status': 'checking', 'checked_at_utc': utc_now(), 'model_id': 'fit_31',
                 'branch': self.c.branch, 'total': 1200, 'zero_steer_cases': 0,
                 'executed': False, 'mutations_performed': False, 'last_publish_error': None}
        try:
            previous = self.previous
            if previous.get('status') != 'published' or previous.get('verified_completed_count') != 1200 \
                    or previous.get('last_published_completed_count') != 1200 \
                    or previous.get('finalization_verified') is not True \
                    or previous.get('last_publish_error'):
                raise PublicationError('No successful, sealed 1,200-case publication is recorded.')
            self.check_repository()
            self.cache_head_matches = False
            self.check_model()
            self.collect_receipts(None)
            self.check_finalization(required=True)
            commit = self.git('rev-parse', 'HEAD').strip()
            remote = self.remote_commit()
            if commit != previous.get('commit') or remote != commit \
                    or previous.get('remote_commit') != commit:
                raise PublicationError('The current remote/local branch differs from the recorded final publication.')
            if any(previous.get(key) != value for key, value in self.finalization_evidence.items()):
                raise PublicationError('The current finalization bytes differ from the recorded successful publication.')
            self.verify_committed_blobs(remote)
            state.update(status='complete', verified_completed_count=1200,
                         last_published_completed_count=1200, commit=commit, remote_commit=remote,
                         verified_file_count=len(self.verified_files),
                         branch_url=f'{REMOTE_URL}/tree/{self.c.branch}/{self.c.prefix}',
                         **self.finalization_evidence)
        except PublicationError as exc:
            state.update(status='failed', last_publish_error=redacted(str(exc)), finalization_verified=False)
        return state

    def stage_candidates(self) -> list[str]:
        allowed_artifacts = {p for r in self.current_receipts.values() for p in r['paths']}
        candidates = []
        for path in sorted(self.c.result_root.rglob('*')):
            if not path.is_file():
                continue
            rel = path.relative_to(self.c.result_root).as_posix()
            parts = PurePosixPath(rel).parts
            if any(x in ('checkpoints', 'logs', '__pycache__') for x in parts) \
                    or path.name in VOLATILE_NAMES or 'auto_resume_last_check' in path.name \
                    or path.name.endswith(('.pending', '.tmp', '.pyc', '.lock')) \
                    or (path.name.startswith('.') and path.name != '.gitignore'):
                continue
            if parts[0] in ('regions', 'images') and rel not in allowed_artifacts:
                continue
            if path.is_symlink() or not path.resolve().is_relative_to(self.c.result_root.resolve()):
                raise PublicationError('A candidate publication file is a symlink/outside the result folder.')
            if path.stat().st_size > 95 * 1024 * 1024 or path.suffix.lower() in ('.zip', '.7z', '.rar'):
                raise PublicationError(f'Large source archives are not publication artifacts: {rel}')
            candidates.append(self.c.prefix + '/' + rel)
        allowed = set(candidates)
        invalid = [p for p in self.staged() if p not in allowed]
        if invalid:
            raise PublicationError('Staged files are not approved, complete publication artifacts: ' + ', '.join(invalid[:8]))
        return candidates

    def write_state(self, state):
        self.c.task.mkdir(parents=True, exist_ok=True)
        pending = self.c.state_file.with_suffix('.json.pending')
        pending.write_text(json.dumps(state, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        pending.replace(self.c.state_file)

    def run(self, execute=False, case_id=None):
        state = {'status': 'checking', 'checked_at_utc': utc_now(),
                 'model_id': 'fit_31', 'total': 1200, 'zero_steer_cases': 0,
                 'branch': self.c.branch, 'requested_case_id': case_id,
                 'repository': REMOTE_URL, 'executed': execute,
                 'last_publish_error': None}
        try:
            self.check_repository()
            self.check_model()
            self.collect_receipts(case_id)
            self.check_finalization()
            state.update(self.finalization_evidence)
            paths = self.stage_candidates()
            state['verified_completed_count'] = len(self.current_receipts)
            state['candidate_file_count'] = len(paths)
            if not execute:
                state['status'] = 'ready_dry_run'
                state['mutations_performed'] = False
                return state
            for first in range(0, len(paths), 250):
                self.git('add', '--', *paths[first:first + 250])
            staged = self.staged()
            if any(not self.scoped(p) or p not in set(paths) for p in staged):
                raise PublicationError('Git staged scope changed during publication; no commit was made.')
            before = self.git('rev-parse', 'HEAD').strip()
            if staged:
                message = f'Save fit_31 negative stability regions ({len(self.current_receipts)}/1200)'
                self.git('commit', '-m', message)
            commit = self.git('rev-parse', 'HEAD').strip()
            self.verify_committed_blobs(commit)
            self.git('push', 'origin', f'HEAD:refs/heads/{self.c.branch}', timeout=240)
            remote_commit = self.remote_commit()
            if remote_commit != commit:
                raise PublicationError('The remote branch does not match the published local commit.')
            state.update(status='published', commit=commit, remote_commit=remote_commit,
                         new_commit_created=commit != before,
                         published_at_utc=utc_now(),
                         last_published_completed_count=len(self.current_receipts),
                         published_cases=self.current_receipts,
                         branch_url=f'{REMOTE_URL}/tree/{self.c.branch}/{self.c.prefix}')
            self.write_state(state)
        except PublicationError as exc:
            state.update(status='failed', last_publish_error=redacted(str(exc)),
                         last_successful_commit=self.previous.get('commit') or self.previous.get('last_successful_commit'),
                         last_published_completed_count=self.previous.get('last_published_completed_count', 0),
                         published_cases=self.previous.get('published_cases', {}),
                         computation_should_continue=True)
            if execute:
                self.write_state(state)
        return state


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case-id', type=int, default=None)
    parser.add_argument('--execute', action='store_true', help='Perform scoped commit/push after all checks.')
    parser.add_argument('--verify-completed', action='store_true',
                        help='Fresh read-only verification of the recorded final 1,200-case publication.')
    args = parser.parse_args(argv)
    if args.case_id is not None and not 1 <= args.case_id <= 1200:
        parser.error('--case-id must be 1..1200; there are no zero-steering cases.')
    if args.verify_completed and (args.execute or args.case_id is not None):
        parser.error('--verify-completed cannot be combined with --execute or --case-id.')
    cfg = Config()
    if args.verify_completed:
        result = Publisher(cfg).verify_completed()
    elif not args.execute:
        result = Publisher(cfg).run(False, args.case_id)
    else:
        cfg.task.mkdir(parents=True, exist_ok=True)
        with (cfg.task / '.publication.lock').open('a+') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                print(json.dumps({'status': 'busy', 'reason': 'Another publisher owns the lifetime lock.'}))
                return 0
            result = Publisher(cfg).run(True, args.case_id)
    # Full receipt cache stays in the external state, not repeated in every log.
    print(json.dumps({k: v for k, v in result.items() if k != 'published_cases'}, ensure_ascii=False, indent=2))
    return 2 if result['status'] == 'failed' else 0


if __name__ == '__main__':
    sys.exit(main())
