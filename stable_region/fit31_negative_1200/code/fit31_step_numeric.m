function [A,zeroTrim]=fit31_step_numeric(C,durationS)
% Exact arithmetic from supplied fullcar_fit31_step_trace; numeric matrix only.
options=C.c;options.steer_deg=0;options.duration=.005;
options.compute_trim_stability=false;
if isfield(options,'trim_seed_y'),options=rmfield(options,'trim_seed_y');end
[~,zeroTrim]=hmc_native_run(C.Dused,options);
assert(zeroTrim.root_found&&zeroTrim.usable);
h=hmc_mex('new',C.Dused,C.c);guard=onCleanup(@()hmc_mex('delete',h)); %#ok<NASGU>
trace=hmc_mex('trajectory',h,zeroTrim.x,zeroTrim.x,C.cfg.dt,durationS);
rows=1:round(.005/C.cfg.dt):numel(trace.time_s);states=trace.state(:,rows);
roll=states(4,:);pitch=states(5,:);
bodyVy=sin(roll).*sin(pitch).*states(33,:)+cos(roll).*states(1,:)+sin(roll).*cos(pitch).*states(10,:);
wheelAngles=zeros(numel(rows),2);
for k=1:numel(rows)
 [~,out]=hmc_mex('rhs',h,states(:,k));wheelAngles(k,:)=rad2deg(out.delta(1:2)).';
end
A=[trace.time_s(rows).',bodyVy.',states(2,:).',rad2deg(roll).',rad2deg(states(11,:)).', ...
 3.6*states(33,:).',wheelAngles(:,1),wheelAngles(:,2),mean(wheelAngles,2),trace.ay_mps2(rows).'];
assert(all(isfinite(A(:))));
end
