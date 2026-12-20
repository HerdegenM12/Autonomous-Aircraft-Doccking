function p = research_jet_flaps(p,fraction)
% RESEARCH_JET_FLAPS Apply a prescribed fraction to the clean polar once.

%% The induced drag term is still calculated by aerodynamics
validateattributes(fraction,{'double'},{'real','scalar','finite','>=',0,'<=',1});
p.CL0 = p.flaps.clean_CL0+fraction*p.flaps.delta_CL0;
p.CD0 = p.flaps.clean_CD0+fraction*p.flaps.delta_CD0;
p.flaps.fraction = fraction;
end
