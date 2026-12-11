"""Station state vector layout."""
R = slice(0, 3)      # position, ECI [m]
V = slice(3, 6)      # CM velocity, ECI [m/s]
Q = slice(6, 10)     # attitude quaternion, scalar-first, body → ECI
W = slice(10, 13)    # body rates [rad/s]
H = slice(13, 16)    # actuator (CMG/wheel) momentum, body [N·m·s]
M = 16               # mass [kg]
E = 17               # battery energy [J]
U = 18               # integrated unmet electrical load [J]
T = slice(19, 22)    # temperatures shell, cabin, radiator [K]
STATE_SIZE = 22
