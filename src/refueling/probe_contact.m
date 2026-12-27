function event = probe_contact(t,q,radius_m)
% PROBE_CONTACT First point-tip intersection in basket coordinates [m].
% Axial zero is the throat. The open mouth has negative axial coordinate.

%% Form the half spaces of the same polygonal frustum used in the viewer
validateattributes(radius_m,{'double'},{'real','finite','positive','scalar'});
t = t(:);
if numel(t) < 2 || ~isequal(size(q),[numel(t),3]) || any(~isfinite([t,q]),'all') || any(diff(t)<=0)
    error('AAR:ProbeHistory','Require increasing times and finite local tip coordinates.');
end
[V,~] = drogue_mesh();
n = size(V,1)/2;
D = radius_m*max(V(:,1));
hub = radius_m*norm(V(n+1,2:3));
c = cos(pi/n);
phi = (2*(0:n-1).'+1)*pi/n;
planes = [-1,0,0;1,0,0;repmat(c*(radius_m-hub)/D,n,1),cos(phi),sin(phi)];
limits = [D;0;repmat(c*hub,n,1)];
event = struct('entry_s',NaN,'time_s',NaN,'kind',"miss",'local_m',[NaN,NaN,NaN]);
entered = false;

%% Clip each tip segment to the frustum, including crossings between samples
ax = q(:,1);
near = find(max(ax(1:end-1),ax(2:end)) >= -D & min(ax(1:end-1),ax(2:end)) <= 0);
for i = near(:).'
    step = q(i+1,:)-q(i,:);
    f = planes*q(i,:).'-limits;
    slope = planes*step.';
    if any(abs(slope) <= 1e-12 & f > 1e-10)
        continue
    end
    lower = slope < -1e-12;
    upper = slope > 1e-12;
    lo = max([0;-f(lower)./slope(lower)]);
    hi = min([1;-f(upper)./slope(upper)]);
    if lo > hi+1e-10
        continue
    end
    for u = [lo,hi]
        point = q(i,:)+u*step;
        hit = abs(planes*point.'-limits) <= 1e-9;
        time = t(i)+u*(t(i+1)-t(i));
        if any(hit(3:end))
            event.kind = "cone";
        elseif hit(1)
            entered = step(1) > 0;
            if entered && isnan(event.entry_s)
                event.entry_s = time;
            end
            continue
        elseif hit(2) && entered && step(1) > 0
            event.kind = "throat";
        else
            continue
        end
        event.time_s = time;
        event.local_m = point;
        return
    end
end
end
