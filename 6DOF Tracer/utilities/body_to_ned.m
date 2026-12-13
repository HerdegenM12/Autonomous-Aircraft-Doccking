function vector_ned = body_to_ned(vector_body, phi, theta, psi)
% BODY_TO_NED Transform body-frame vector into NED frame

R = rotation_matrix(phi, theta, psi);

vector_ned = R * vector_body;

end
