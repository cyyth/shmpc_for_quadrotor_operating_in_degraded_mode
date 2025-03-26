function [q, qdot, qddot] = cycloidal_traj(t, T, qi, qf)
    
    ti = 0;
    tf = T;

    t(find(t>T)) = tf;
    t(find(t<ti)) = ti;

    
    qe = qf-qi;
    te = tf-ti;
    
    s1 = (2*pi.*(t-ti))./te;
    q = qe.*((t-ti)/te - (2*pi)\sin(s1)) + qi;
    qdot = qe./te.*(1-cos(s1));
    qddot = (2.*pi.*qe)./(te).^2 .*sin(s1);
end