function contextFile=fit31_prepare_context(jobID,configFile)
% Fresh condition trim; canonical D is already calibrated.
R=jsondecode(fileread(configFile));
addpath(R.runtime_kernel,fullfile(R.runtime_kernel,'stable_region','code'),'-begin');
verify_files(R.model_files);verify_files(R.runtime_files);verify_files(R.compute_code);
assert(strcmp(which('hmc_mex'),fullfile(R.runtime_kernel,['hmc_mex.' mexext])),'FIT31:Signature','Wrong RHS binary.');
assert(jobID>=1&&jobID<=1200&&fix(jobID)==jobID,'FIT31:Case','Invalid case ID.');
assert(strcmp(stable_region_sha256(R.case_index_file),R.case_index_sha256),'FIT31:Signature','Case index bytes changed.');
index=jsondecode(fileread(R.case_index_file));J=index.cases(jobID);
assert(J.command_steer_deg<0,'FIT31:Case','Zero/positive cases excluded.');
directory=fullfile(R.base,'contexts');if ~isfolder(directory),mkdir(directory);end
contextFile=fullfile(directory,sprintf('case_%04d.mat',jobID));
receiptFile=fullfile(directory,sprintf('case_%04d.json',jobID));
if isfile(contextFile)
 old=load(contextFile,'Context');C=old.Context;
 assert(strcmp(C.batch_signature,R.batch_signature)&&C.job_id==jobID,'FIT31:Signature','Saved context differs.');
 assert(isfile(receiptFile),'FIT31:Signature','Saved context checksum missing.');
 receipt=jsondecode(fileread(receiptFile));
 assert(strcmp(receipt.context_sha256,stable_region_sha256(contextFile)),'FIT31:Signature','Saved context changed.');
 return;
end
canonical=load(R.shared_model_file,'D','steeringRatio');archive=load(R.contexts_template_file,'saveContexts');
template=archive.saveContexts{J.wear_case_id,1};
assert(isequaln(template.Dused,canonical.D),'FIT31:Signature','Archived/canonical D differ.');
c=template.c;if isfield(c,'trim_seed_y'),c=rmfield(c,'trim_seed_y');end
c.speed_kmh=J.speed_kmh;c.mu=J.mu;c.wear=reshape(J.wear,1,4);
c.steer_deg=J.command_steer_deg*canonical.steeringRatio;c.duration=.005;
[~,T]=hmc_native_run(canonical.D,c);
assert(T.root_found&&T.usable&&numel(T.x)==34&&all(isfinite(T.x)),'FIT31:Trim','No finite usable own equilibrium.');
c.duration=10;Q=HMC_FullCar_Revised('configuration',c,c.wear,canonical.D);
h=hmc_mex('new',canonical.D,c);guard=onCleanup(@()hmc_mex('delete',h));
[~,O]=hmc_mex('rhs',h,T.x);actual=mean(O.delta(1:2))*180/pi;clear guard;
% External static MF constants remain frozen; never derive from dynamic D.
reference=template.cfg.reference;reference.ux=J.speed_kmh/3.6;reference.mu=J.mu;
reference.wear=reshape(J.wear,1,4);reference.mu_scale_x=J.mu/.9;reference.mu_scale_y=J.mu/.9;
reference.delta=[actual;actual;0;0]*pi/180;reference.cdelta=cos(reference.delta);reference.sdelta=sin(reference.delta);
reference.reference_mode='model_actual_front_trim';
reference.reference_definition='Frozen static MF H at own actual mean front trim steering';
gridFile=R.reference_grid_file;
if J.archived_carsim_comparison_available
 tag=sprintf('C%d_m%03d',J.wear_case_id,round(10*abs(J.command_steer_deg)));
 gridFile=fullfile(R.package_root,'improvement','carsim_fine_full',tag,'region.mat');
end
native=load(gridFile,'RESEARCH2D');record=native.RESEARCH2D.CASE;if iscell(record),record=record{1};end
v=reshape(record.grid.vc,1,[]);r=reshape(record.grid.r,1,[]);
assert(numel(v)==61&&numel(r)==121&&max(abs(v-(-30:30)/10))<1e-12&&max(abs(r-(-60:60)/40))<1e-12,'FIT31:Grid','Native lattice changed.');
[V,Y]=ndgrid(v,r);H=reference_handling([V(:),Y(:)],reference);Htrim=reference_handling(T.x(1:2)',reference);
cfg=template.cfg;cfg.reference=reference;cfg.mu=J.mu;cfg.threads=R.native_threads;cfg.trim_inside_reference=logical(Htrim.inside);
assert(isequal(cfg.horizons,[5 10])&&cfg.dt==.0005&&cfg.observe_dt==.001&&cfg.window_start_inclusive&&~cfg.main_requires_ay&&cfg.early_reject_final&&cfg.terminal_window==1&&isequal(cfg.terminal_tolerance,[.1 .005 .2 .2 .5 .5 .5]),'FIT31:Policy','Observation policy changed.');
assert(isequal(c.I_mA,[950 950 950 950])&&isequal(c.spring_modes,[2 2 2 2]),'FIT31:Signature','Frozen suspension changed.');
Context=struct('model_id','fit_31','job_id',jobID,'condition_id',J.condition_id, ...
 'wear_case_id',J.wear_case_id,'wear_label',J.wear_label,'speed_kmh',J.speed_kmh,'mu',J.mu,'wear',reshape(J.wear,1,4), ...
 'command_steer_deg',J.command_steer_deg,'actual_front_steer_deg',actual,'command_multiplier',canonical.steeringRatio, ...
 'c',c,'Q',Q,'T',T,'Dused',canonical.D,'cfg',cfg,'grid',struct('vc',v,'r',r), ...
 'reference_grid_sha256',stable_region_sha256(gridFile),'reference_mask',reshape(logical(H.inside),size(V)), ...
 'reference_mode','shared_physical_model_own_actual_trim','reference_trim',Htrim,'main_region_known_empty',~cfg.trim_inside_reference, ...
 'frozen_shared_model_sha256',R.frozen_shared_model_sha256,'native_rhs_binary_sha256',R.native_rhs_binary_sha256, ...
 'native_binary_sha256',R.native_binary_sha256,'batch_signature',R.batch_signature, ...
 'archived_carsim_comparison_available',logical(J.archived_carsim_comparison_available), ...
 'parameters_reapplied',false,'condition_specific_refit',false,'status','prepared', ...
 'initialization','Frozen fit31 lift, own trim, zero tire restart');
pending=[contextFile '.pending'];save(pending,'Context','-v7');[ok,msg]=movefile(pending,contextFile,'f');assert(ok,msg);
receipt=struct('job_id',jobID,'batch_signature',R.batch_signature,'context_sha256',stable_region_sha256(contextFile), ...
 'reference_nodes',nnz(Context.reference_mask),'trim_in_own_H',cfg.trim_inside_reference,'actual_front_steer_deg',actual, ...
 'trim_residual',T.residual_norm,'status','prepared');atomic_json(receiptFile,receipt);
fprintf('PREPARED fit31 case=%d C%d speed=%g mu=%g command=%g actual=%g H=%d trim_in_H=%d\n',jobID,J.wear_case_id,J.speed_kmh,J.mu,J.command_steer_deg,actual,nnz(Context.reference_mask),cfg.trim_inside_reference);
end
function verify_files(files)
for i=1:numel(files)
 assert(isfile(files(i).path)&&strcmp(stable_region_sha256(files(i).path),files(i).sha256),'FIT31:Signature','Frozen bytes changed: %s',files(i).path);
end
end
function atomic_json(file,value)
pending=[file '.pending'];fid=fopen(pending,'w');assert(fid>=0);fprintf(fid,'%s\n',jsonencode(value));fclose(fid);[ok,msg]=movefile(pending,file,'f');assert(ok,msg);
end
