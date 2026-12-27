function [m,p]=validate33(m)
% Validate a complete mission before changing a live configuration.
root=fileparts(mfilename('fullpath'));
for part={'control','dynamics','environment','navigation','simulation','utilities','vehicles','visualization'}
    addpath(fullfile(root,part{1}),'-begin');
end
if ~isstruct(m) || ~isscalar(m) || ~isequal(sort(fieldnames(m)),sort(fieldnames(defaults33())))
    error('AAR:Schema33','Expected one complete Phase 33 scenario with no extra fields.');
end
fields=fieldnames(m);
for k=1:numel(fields)
    key=fields{k};
    if strcmp(key,'viewer'), continue; end
    validateattributes(m.(key),{'double'},{'scalar','real','finite'},'validate33',key);
end
assert(m.version==1,'AAR:Version33','Unsupported scenario version.');
if isstring(m.viewer) && isscalar(m.viewer), m.viewer=char(m.viewer); end
if ~ischar(m.viewer) || ~isrow(m.viewer) || ~any(strcmpi(m.viewer,{'auto','matlab','browser','off'}))
    error('AAR:Viewer33','Use auto, matlab, browser or off for the viewer.');
end
m.viewer=lower(m.viewer);
assert(ismember(m.speedup,[1 4 10 30 60 120]),'AAR:Rate33','Choose 1, 4, 10, 30, 60 or 120x.');
validateattributes(m.seed,{'double'},{'integer','>=',1,'<',2^32},'validate33','seed');
validateattributes(m.limit_s,{'double'},{'integer','>=',1,'<=',14400},'validate33','limit_s');
bounds(m.tankerAltitude_m,150,9244,'Tanker altitude (m)');
bounds(m.tankerTAS_ms,140,156,'Tanker TAS (m/s)');
bounds(m.receiverAltitude_m,50,9100,'Receiver altitude (m)');
bounds(m.receiverTAS_ms,65,156,'Receiver TAS (m/s)');
m.tankerHeading_deg=mod(m.tankerHeading_deg,360);
m.receiverHeading_deg=mod(m.receiverHeading_deg,360);
p.forward=[cosd(m.tankerHeading_deg);sind(m.tankerHeading_deg)];
p.right=[-p.forward(2);p.forward(1)];
p.startNE=-m.aft_m*p.forward+m.right_m*p.right;
p.stationNE=-1500*p.forward;
p.target_m=m.tankerAltitude_m-100;
p.horizontal_m=hypot(m.aft_m,m.right_m);
p.range_m=hypot(p.horizontal_m,m.tankerAltitude_m-m.receiverAltitude_m);
assert(isfinite(p.range_m) && isfinite(p.range_m^2),'AAR:Offset33','Check the offsets. Use metres in the local coordinate frame.');
a=tanker_loading(217000,1);
b=research_jet_parameters();
b.flaps.clean_CD0=0.020; b.k=0.057;
b=research_jet_flaps(b,0);
p.tankerTrim=checkTrim('Tanker',m.tankerTAS_ms,m.tankerAltitude_m,a);
p.receiverTrim=checkTrim('Receiver',m.receiverTAS_ms,m.receiverAltitude_m,b);
checkTrim('Receiver at station',m.tankerTAS_ms,p.target_m,b);
p.notes={};
if p.range_m<=1000
    p.notes{end+1}='Initial separation is within the 1,000 m caution threshold.';
end
if m.limit_s<120
    p.notes{end+1}='Short test only. The hold requires 120 s.';
elseif m.tankerTAS_ms>=156
    p.notes{end+1}='No commanded speed margin behind the tanker. A timeout is likely.';
elseif m.aft_m>1500+(156-m.tankerTAS_ms)*(m.limit_s-120)+15
    p.notes{end+1}='The initial gap may exceed the available closing time.';
end
end

function bounds(x,lo,hi,label)
if x<lo || x>hi
    error('AAR:Bounds33','%s must be between %g and %g.',label,lo,hi);
end
end

function x=checkTrim(label,v,h,plane)
d=level_flight_demand(v,h,plane);
if ~strcmp(d.status,'within_limits')
    error('AAR:Trim33','%s cannot sustain %.2f m/s at %.0f m (%s). Change speed or altitude.', ...
        label,v,h,strrep(d.status,'_',' '));
end
x=aircraft_trim(v,h,plane);
end
