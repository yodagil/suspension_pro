function R=fit31_runtime_init(location)
% Linux/Octave adapter for the unchanged supplied fit_31 source and frozen D.
% No argument: detect either this job's runtime/ or a published prefix/code/.
% An optional location is the job/published base directory, or a JSON file
% containing {"base":"/path/to/base"}. Relative JSON bases use its directory.
assert(exist('OCTAVE_VERSION','builtin')~=0,'This adapter validates GNU Octave/Linux.');
adapterDirectory=fileparts(mfilename('fullpath'));
if nargin<1||isempty(location)
 base=fileparts(adapterDirectory);
else
 assert(ischar(location),'Provide a base directory or JSON config filename.');
 if isfile(location)
  configFile=canonicalize_file_name(location);settings=jsondecode(fileread(configFile));
  assert(isfield(settings,'base')&&ischar(settings.base),'Runtime JSON must contain a base directory.');
  base=settings.base;
  if isempty(regexp(base,'^/','once')),base=fullfile(fileparts(configFile),base);end
 else
  base=location;
 end
end
base=canonicalize_file_name(base);assert(~isempty(base)&&isfolder(base),'Runtime base directory does not exist.');
if isfile(fullfile(base,'model','shared_vehicle_model.mat'))
 layout='published';package=base;runtime=fullfile(base,'code');
 modelDirectory=fullfile(base,'model');kernel=fullfile(modelDirectory,'kernel');
 buildDirectory=fullfile(base,'runtime_build');
else
 layout='archived_job';runtime=fullfile(base,'runtime');
 package=fullfile(base,'package','HMC_FullCar_fit31');
 modelDirectory=fullfile(package,'improvement','shared_fullcar','fit_31');
 kernel=fullfile(runtime,'kernel');buildDirectory=runtime;
end
code=fullfile(kernel,'stable_region','code');
shared=fullfile(modelDirectory,'shared_vehicle_model.mat');
assert(isfile(shared)&&isfolder(kernel)&&isfolder(code),'Expected frozen model layout is missing.');
addpath(kernel,code,runtime,'-begin');
native=fullfile(kernel,['hmc_mex.' mexext]);region=fullfile(code,['hmc_region_mex.' mexext]);
assert(isfile(native)&&isfile(region), ...
 'Build the supplied kernels first: bash code/build_fit31_octave.sh (published layout).');
assert(strcmp(canonicalize_file_name(which('hmc_mex')),canonicalize_file_name(native)));
assert(strcmp(canonicalize_file_name(which('hmc_region_mex')),canonicalize_file_name(region)));
assert(strcmp(stable_region_sha256(shared),'9153538599aaa25dbedbef6cb8d1e3c1fc09f33bb34a33656c5836563f6e6f20'));
S=load(shared,'D','steeringRatio');
R=struct('base',base,'runtime',runtime,'package',package,'kernel',kernel,'code',code, ...
 'D',S.D,'steeringRatio',S.steeringRatio,'runtime_name','GNU Octave','runtime_version',OCTAVE_VERSION, ...
 'native_mex_sha256',stable_region_sha256(which('hmc_mex')), ...
 'region_mex_sha256',stable_region_sha256(which('hmc_region_mex')), ...
 'frozen_D_sha256',stable_region_sha256(shared),'layout',layout, ...
 'model_directory',modelDirectory,'contexts_file',fullfile(modelDirectory,'calibrated_contexts.mat'), ...
 'build_directory',buildDirectory);
end
