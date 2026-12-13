function vector_body = ned_to_body(vector_ned, phi, theta, psi)
% NED_TO_BODY Transform NED-frame vector into body frame

R = rotation_matrix(phi, theta, psi);

vector_body = R.' * vector_ned;

end
