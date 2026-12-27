function test_phase33_ui()
% Run in a graphics-enabled MATLAB session.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,'-begin');
f=mission_setup33('off');
guard=onCleanup(@()delete(f));
item=@(tag)findall(f,'Tag',tag);
t=item('tankerTAS_ms');
go=item('Run33');
assert(strcmp(go.Enable,'on'));
t.Value=160;
feval(t.ValueChangedFcn,t,[]);
assert(strcmp(go.Enable,'off'));
reset=item('Reset33');
feval(reset.ButtonPushedFcn,reset,[]);
assert(strcmp(go.Enable,'on') && abs(t.Value-154.333333333333)<1e-8);
both=item('RandomBoth33');
feval(both.ButtonPushedFcn,both,[]);
heading=item('tankerHeading_deg');
assert(heading.Value==127);
disp('PASS | Form validation, reset and seeded randomization.')
end
