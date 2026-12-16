function outputFile=fit31_run_case(jobID,configFile)
% Original fit31 both-horizon grid/center policy with signed checkpoints.
R=jsondecode(fileread(configFile));contextFile=fit31_prepare_context(jobID,configFile);
S=load(contextFile,'Context');C=S.Context;contextSHA=stable_region_sha256(contextFile);
outputDir=fullfile(R.output_root,'regions');if ~isfolder(outputDir),mkdir(outputDir);end
outputFile=fullfile(outputDir,sprintf('case_%04d.mat',jobID));
if isfile(outputFile)
 old=load(outputFile,'RESEARCH2D');m=old.RESEARCH2D.meta;
 assert(m.job_id==jobID&&strcmp(m.batch_signature,R.batch_signature)&&strcmp(m.context_sha256,contextSHA)&&strcmp(m.native_binary_sha256,R.native_binary_sha256),'FIT31:Signature','Existing result signature differs.');
 return;
end
started=tic;cfg=C.cfg;v=C.grid.vc;r=C.grid.r;
[V,Y]=ndgrid(v,r);[CV,CR]=ndgrid((v(1:end-1)+v(2:end))/2,(r(1:end-1)+r(2:end))/2);
hc=reference_handling([CV(:),CR(:)],cfg.reference);HC=reshape(logical(hc.inside),size(CV));
H=C.reference_mask;final=false([size(H),2]);centerFinal=false([size(HC),2]);
raw=struct();centerRaw=struct();vertexProof=struct();centerProof=struct();ids=[];candidate=[];nV=0;nC=0;
proof=struct('model_id','fit_31','job_id',jobID,'model_binary',R.native_binary_sha256, ...
 'native_rhs_binary_sha256',R.native_rhs_binary_sha256,'context_sha256',contextSHA, ...
 'frozen_shared_model_sha256',R.frozen_shared_model_sha256,'batch_signature',R.batch_signature, ...
 'cfg',rmfield(cfg,'threads'),'grid_Vy',v,'grid_r',r);
if cfg.trim_inside_reference
 handle=hmc_region_mex('new',C.Dused,C.c);guard=onCleanup(@()hmc_region_mex('delete',handle));
 ids=find(H);nV=numel(ids);
 if ~isempty(ids)
  points=[V(ids),Y(ids)];[passed,raw,vertexProof]=checkpointed(handle,points,C,cfg,R,'vertices',proof);
  final=place(final,ids,passed);raw.initial_points=points;raw.initial_grid_linear_index_1based=ids;
 end
 % Both Final5 and Final10 nominate centers; initial center must also pass H.
 candidate=find(any(four(final),3)&HC);nC=numel(candidate);
 if ~isempty(candidate)
  points=[CV(candidate),CR(candidate)];[passed,centerRaw,centerProof]=checkpointed(handle,points,C,cfg,R,'centers',proof);
  centerFinal=place(centerFinal,candidate,passed);centerRaw.initial_points=points;centerRaw.initial_cell_linear_index_1based=candidate;
 end
 clear guard;
end
cells=four(final)&centerFinal;weights=diff(v(:))*diff(r(:))';
area5=sum(weights(cells(:,:,1)));area10=sum(weights(cells(:,:,2)));
kind='integrated';if ~cfg.trim_inside_reference,kind='trim_outside_reference';elseif ~any(H(:)),kind='empty_reference_grid';end
region=struct('cell_mask',cells(:,:,2),'cell_mask_5s',cells(:,:,1),'centers_final',centerFinal,'centers_H',HC, ...
 'candidate_centers',nC,'center_points',[CV(candidate),CR(candidate)],'center_candidate_indices_1based',candidate, ...
 'accepted_cells',nnz(cells(:,:,2)),'accepted_cells_5s',nnz(cells(:,:,1)), ...
 'cell_area',area10,'cell_area_5s',area5,'certified_continuous',false);
payload=struct('grid',C.grid,'handling',struct('mask',H),'masks',struct('reference',H,'final',final), ...
 'region',region,'trim',C.T,'trim_in_reference',cfg.trim_inside_reference,'wear',C.wear,'wear_case_id',C.wear_case_id, ...
 'raw',raw,'center_raw',centerRaw,'checkpoint_proof',vertexProof,'center_checkpoint_proof',centerProof,'model_configuration',C.c);
meta=struct('schema','fit31_negative_1200_case_v1','model_id','fit_31','model','fit31_shared_hmc34','status','complete', ...
 'job_id',jobID,'condition_id',C.condition_id,'wear_case_id',C.wear_case_id,'wear_label',C.wear_label, ...
 'speed_kmh',C.speed_kmh,'mu',C.mu,'wear',C.wear,'steer_target_deg',C.command_steer_deg,'command_steer_deg',C.command_steer_deg, ...
 'reference_mode',C.reference_mode,'reference_actual_front_steer_deg',rad2deg(mean(cfg.reference.delta(1:2))), ...
 'model_actual_front_steer_deg',C.actual_front_steer_deg,'horizons_s',cfg.horizons,'source_mode','one_frozen_fit31_shared_model_all_conditions', ...
 'completion_kind',kind,'frozen_shared_model_sha256',R.frozen_shared_model_sha256,'package_archive_sha256',R.package_archive_sha256, ...
 'native_binary_sha256',R.native_binary_sha256,'mex_sha256',R.native_binary_sha256,'native_rhs_binary_sha256',R.native_rhs_binary_sha256, ...
 'context_sha256',contextSHA,'batch_signature',R.batch_signature,'omp_threads',cfg.threads,'wall_seconds',toc(started), ...
 'vertex_trajectories',nV,'center_trajectories',nC,'parameters_reapplied',false,'condition_specific_refit',false, ...
 'runtime','GNU Octave','runtime_version',OCTAVE_VERSION,'archived_carsim_comparison_available',C.archived_carsim_comparison_available, ...
 'new_actual_carsim_execution',false,'certified_invariant',false,'outside_reference_semantics','untested; not demonstrated unstable');
RESEARCH2D=struct('meta',meta,'CASE',{{payload}},'cfg',cfg);
pending=[outputFile '.pending'];save(pending,'RESEARCH2D','-v7');[ok,msg]=movefile(pending,outputFile,'f');assert(ok,msg);
summary=struct('job_id',jobID,'status','complete','completion_kind',kind,'batch_signature',R.batch_signature, ...
 'context_sha256',contextSHA,'mat_file',outputFile,'mat_sha256',stable_region_sha256(outputFile),'reference_nodes',nnz(H), ...
 'final_nodes_5s',nnz(final(:,:,1)),'final_nodes_10s',nnz(final(:,:,2)), ...
 'accepted_cells_5s',nnz(cells(:,:,1)),'accepted_cells_10s',nnz(cells(:,:,2)), ...
 'cell_area_5s',area5,'cell_area_10s',area10,'candidate_centers',nC,'wall_seconds',meta.wall_seconds,'trim_in_reference',cfg.trim_inside_reference);
summaryDir=fullfile(R.base,'case_summaries');if ~isfolder(summaryDir),mkdir(summaryDir);end
atomic_json(fullfile(summaryDir,sprintf('case_%04d.json',jobID)),summary);
fprintf('FINISHED fit31 case=%d C%d speed=%g mu=%g steer=%g Final5=%d Final10=%d integrated=%d+%d seconds=%.3f\n', ...
 jobID,C.wear_case_id,C.speed_kmh,C.mu,C.command_steer_deg,nnz(cells(:,:,1)),nnz(cells(:,:,2)),nV,nC,toc(started));
end
function [passed,record,receipt]=checkpointed(handle,points,C,cfg,R,stage,proof)
block=R.checkpoint_block_size;count=size(points,1);chunks=ceil(count/block);
passed=false(count,numel(cfg.horizons));parts=cell(chunks,1);files=cell(chunks,1);
directory=fullfile(R.base,'checkpoints',sprintf('case_%04d',C.job_id),R.native_binary_sha256(1:12));
if ~isfolder(directory),mkdir(directory);end
for k=1:chunks
 if isfile(R.stop_file),error('FIT31:IntentionalStop','Stop requested; verified checkpoints retained.');end
 indices=(k-1)*block+1:min(k*block,count);coords=points(indices,:);
 filename=fullfile(directory,sprintf('%s_%04d.mat',stage,k));
 if isfile(filename)
  P=load(filename,'Pack');Pack=P.Pack;
  assert(isequaln(Pack.proof,proof)&&isequal(Pack.coords,coords),'FIT31:Signature','Checkpoint condition/model/order changed.');
  raw=Pack.raw;
 else
  state=HMC_FullCar_Revised('lift',coords,C.Q,C.c,C.T);timer=tic;
  raw=hmc_region_mex('region_rollout',handle,state,C.T.x,cfg);validate_raw(raw,numel(indices));
  Pack=struct('proof',proof,'coords',coords,'initial_state',state,'raw',raw);
  pending=[filename '.pending'];save(pending,'Pack','-v7');[ok,msg]=movefile(pending,filename,'f');assert(ok,msg);
  fprintf('case=%d %s chunk=%d/%d points=%d seconds=%.3f\n',C.job_id,stage,k,chunks,numel(indices),toc(timer));
 end
 validate_raw(raw,numel(indices));passed(indices,:)=logical(raw.final);parts{k}=raw;
 files{k}=struct('path',filename,'sha256',stable_region_sha256(filename));
 progress=struct('job_id',C.job_id,'stage',stage,'completed',indices(end),'total',count,'checkpoint',filename,'batch_signature',R.batch_signature);
 atomic_json(fullfile(R.base,'active_case.json'),progress);
end
record=join_raw(parts);receipt=struct('per_point_checkpoints',directory,'stage',stage,'count',count,'chunks',chunks,'proof',proof,'files',{files});
end
function validate_raw(raw,n)
assert(isequal(size(raw.final),[n 2])&&all(isfinite(raw.final(:)))&&all(ismember(raw.final(:),[0 1])),'FIT31:Numerics','Nonbinary/nonfinite classification.');
assert(size(raw.final_state,1)==34&&size(raw.final_state,2)==n&&all(isfinite(raw.final_state(:))),'FIT31:Numerics','Nonfinite state is failure, not an empty region.');
assert(all(cellfun(@isempty,raw.error_message)),'FIT31:Numerics','Native numerical exception.');
end
function raw=join_raw(parts)
raw=parts{1};fixed={'final_state','trace','trace_columns','error_message','schema','dt_s','observe_dt_s','horizons_s','terminal_tolerance','terminal_target','window_start_inclusive','main_requires_ay','reference_definition'};
names=setdiff(fieldnames(raw),fixed);
for i=2:numel(parts)
 part=parts{i};
 for j=1:numel(names),name=names{j};raw.(name)=[raw.(name);part.(name)];end
 raw.final_state=[raw.final_state,part.final_state];raw.error_message=[raw.error_message;part.error_message];
 assert(isempty(part.trace),'FIT31:Policy','Production mode must not store full traces.');
end
end
function out=place(out,ids,mask)
for i=1:size(out,3),layer=out(:,:,i);layer(ids)=logical(mask(:,i));out(:,:,i)=layer;end
end
function out=four(f)
out=f(1:end-1,1:end-1,:)&f(2:end,1:end-1,:)&f(1:end-1,2:end,:)&f(2:end,2:end,:);
end
function atomic_json(file,value)
pending=[file '.pending'];fid=fopen(pending,'w');assert(fid>=0);fprintf(fid,'%s\n',jsonencode(value));fclose(fid);[ok,msg]=movefile(pending,file,'f');assert(ok,msg);
end
