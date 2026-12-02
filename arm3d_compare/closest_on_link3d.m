function s = closest_on_link3d(q, link, c, P)
%CLOSEST_ON_LINK3D  Fraction s (0..1) along a link of the point nearest c.
%   Same projection as the planar version, now with 3D vectors:
%   s = ((c - a) . (b - a)) / |b - a|^2, clamped to the segment.
Pj = arm3d_joints(q, P);
a = Pj(:,link);
b = Pj(:,link+1);
ab = b - a;
s = ((c - a).'*ab) / (ab.'*ab);
s = min(max(s, 0), 1);
end
