#!/usr/bin/env python3
"""Freeze strictly negative fit31 condition inputs; never starts a worker."""
from pathlib import Path
import argparse, csv, hashlib, json
BASE=Path('/workspace/work/fit31_negative_1200')
WEARS=[[0,0,0,0],[25,25,0,0],[50,50,25,25],[0,0,25,25],[25,25,50,50]]
ANGLES=[-.5,-1.,-1.5,-2.,-2.5,-3.,-3.5,-4.]
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for b in iter(lambda:f.read(4*1024*1024),b''): h.update(b)
 return h.hexdigest()
def atomic(p,d):
 p=Path(p);p.parent.mkdir(parents=True,exist_ok=True);q=p.with_suffix(p.suffix+'.pending');q.write_text(json.dumps(d,indent=2,allow_nan=False)+'\n');q.replace(p)
def cases():
 out=[]
 for w,wear in enumerate(WEARS,1):
  cid=0
  for speed in range(50,101,10):
   for mu in [.5,.6,.7,.8,.9]:
    for angle in ANGLES:
     cid+=1;out.append(dict(job_id=len(out)+1,condition_id=cid,wear_case_id=w,wear_label=f'C{w}',speed_kmh=speed,mu=mu,command_steer_deg=angle,wear=wear,archived_carsim_comparison_available=speed==70 and mu==.6 and angle>=-3.5))
 assert len(out)==1200 and all(x['command_steer_deg']<0 for x in out)
 assert sum(x['archived_carsim_comparison_available'] for x in out)==35
 return out
def make(base,output):
 package=base/'package/HMC_FullCar_fit31';fit=package/'improvement/shared_fullcar/fit_31';kernel=package/'improvement/shared_fullcar/front_alpha_contact_plane_probe/kernel';runtime=base/'runtime/kernel'
 relative=['HMC_FullCar_Revised.m','hmc_native_run.m','hmc_native.cpp','hmc_mex.cpp','tire_fields.inc','stable_region/code/hmc_region_mex.cpp','stable_region/code/reference_handling.m','stable_region/code/stable_region_sha256.m']
 model=[fit/'shared_vehicle_model.mat',fit/'calibrated_contexts.mat',fit/'candidate_frozen.json',package/'improvement/carsim_fine_full/C1_m005/region.mat']+[kernel/p for p in relative]
 binaries=[runtime/'hmc_mex.mex',runtime/'stable_region/code/hmc_region_mex.mex']
 for p in model+binaries: assert p.is_file(),str(p)
 for p in relative: assert sha(runtime/p)==sha(kernel/p),p
 def signatures(paths):return [dict(path=str(p),sha256=sha(p)) for p in paths]
 compute=[base/'code/fit31_prepare_context.m',base/'code/fit31_run_case.m']
 model += sorted((package/'improvement/carsim_fine_full').glob('C*_m*/region.mat'))
 model=list(dict.fromkeys(model))
 model_files=signatures(model);runtime_files=signatures([runtime/p for p in relative]+binaries);code_files=signatures(compute);rows=cases()
 signature_input=dict(schema='fit31_negative_1200_inputs_v1',model_id='fit_31',archive_sha256='dba8690a0ecd298c863b62c680e0c8a1503d45d5a54f326c47e5cb30498a2c8b',shared_model_sha256=sha(fit/'shared_vehicle_model.mat'),model_files=model_files,runtime_files=runtime_files,compute_code=code_files,cases=rows,grid_policy='archived35 exact pertag native axes; otherconditions canonical C1_m005 axes',reference_mode='shared_physical_model_own_actual_trim',policy='Original fit31 both-horizon four vertices AND actual centers, center H required; one fixed canonical D and command multiplier; no recalibration')
 batch=hashlib.sha256(json.dumps(signature_input,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
 config=dict(schema='fit31_negative_1200_runner_v1',base=str(base),package_root=str(package),runtime_kernel=str(runtime),output_root=str(output),model_id='fit_31',shared_model_file=str(fit/'shared_vehicle_model.mat'),contexts_template_file=str(fit/'calibrated_contexts.mat'),reference_grid_file=str(package/'improvement/carsim_fine_full/C1_m005/region.mat'),frozen_shared_model_sha256=signature_input['shared_model_sha256'],package_archive_sha256=signature_input['archive_sha256'],native_rhs_binary_sha256=sha(binaries[0]),native_binary_sha256=sha(binaries[1]),model_files=model_files,runtime_files=runtime_files,compute_code=code_files,batch_signature=batch,case_index_file=str(base/'case_index.json'),checkpoint_block_size=64,native_threads=4,resource_lock='/workspace/work/suspension_pro/stable_region/carsim_fullcar_1050/.compute.lock',ready_gate_file=str(base/'validation/ready_to_run.json'),stop_file=str(base/'manual_stop.flag'),publish_hook=str(base/'publish_fit31.py'),artifact_script=str(base/'code/fit31_artifacts.py'))
 path=base/'run_config.json'
 if path.exists(): assert json.loads(path.read_text())['batch_signature']==batch,'Existing batch signature differs; use versioned folder.'
 atomic(base/'input_signature.json',signature_input);atomic(base/'case_index.json',dict(model_id='fit_31',total=1200,zero_steer_cases=0,batch_signature=batch,cases=rows));config['case_index_sha256']=sha(base/'case_index.json');atomic(path,config)
 with (base/'case_index.csv').open('w',newline='') as f:
  writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
 return config
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--base',type=Path,default=BASE);p.add_argument('--output-root',type=Path,required=True);a=p.parse_args();r=make(a.base.resolve(),a.output_root.resolve());print(json.dumps(dict(config=str(a.base/'run_config.json'),batch_signature=r['batch_signature'],cases=1200,zero_steer_cases=0,worker_started=False)))
