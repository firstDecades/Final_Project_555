function s = closest_on_link(q, link, c, L)
%CLOSEST_ON_LINK  Fraction s (0..1) along a link of the point closest to c.
%   Projects c onto the segment from joint `link` to joint `link+1`
%   and clamps the result to the segment. That point is the one the
%   obstacle constraint watches for this link.
Pj = arm_joints(q, L);
a = Pj(:,link);
b = Pj(:,link+1);
ab = b - a;
s = ((c - a).'*ab) / (ab.'*ab);
s = min(max(s, 0), 1);
end
