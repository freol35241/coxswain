# Vendored protos

Everything here but coxswain_conn.proto is vendored unmodified from
https://github.com/RISE-Maritime/keelson at commit
e285d1ef081a6039a43ea841ad768b51bfc97f4e, the head of keelson #489: dev after
0.6.0-pre.19, plus emergency stop and control ownership (D-041). The pin goes
back to a release once one has them. subjects.yaml and interfaces.yaml are
Keelson's registries, read by the conformance tests.

coxswain_conn.proto is coxswain-specific: the conn claim and grant protocol,
replaced by Keelson's control ownership (D-041).
