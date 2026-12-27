function m=random33(m,both)
% Deterministic draw using a private RNG. Preserve time limit and replay choices.
if nargin<1, m=defaults33(); end
if nargin<2, both=false; end
validateattributes(m.seed,{'double'},{'scalar','integer','>=',1,'<',2^32});
s=RandStream('mt19937ar','Seed',m.seed);
u=rand(s,8,1);
if both
    m.tankerAltitude_m=round(7200+1800*u(6));
    m.tankerHeading_deg=floor(360*u(7));
    m.tankerTAS_ms=round(150+4.5*u(8),2);
end
m.receiverAltitude_m=round(100+9000*u(1));
m.receiverHeading_deg=floor(360*u(2));
m.receiverTAS_ms=round(100+40*u(3),1);
m.aft_m=round(1700+2300*u(4));
m.right_m=round(-2000+4000*u(5));
m=validate33(m);
end
