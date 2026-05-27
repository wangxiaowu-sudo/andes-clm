"""ZIP plus induction-motor composite load for ANDES.

This prototype follows the same replacement pattern as ANDES ``ZIP`` and
``FLoad``: it references an existing ``PQ`` load, reads its solved power-flow
P/Q as the pre-disturbance load, disables the referenced ``PQ`` during dynamic
initialization, and injects the composite load through the connected bus.
"""

from __future__ import annotations

from andes.core import (
    Algeb,
    ConstService,
    ExtAlgeb,
    ExtParam,
    ExtService,
    IdxParam,
    Model,
    ModelData,
    NumParam,
    State,
)
from andes.core.service import InitChecker
from andes.core.discrete import Limiter


class CLMData(ModelData):
    """Input data for a ZIP plus induction-motor composite load."""

    def __init__(self):
        ModelData.__init__(self)

        self.pq = IdxParam(
            model="PQ",
            mandatory=True,
            info="idx of the PQ load to replace",
        )

        self.kpz = NumParam(default=35.0, tex_name="K_{PZ}", unit="%",
                            info="ZIP active constant-impedance percentage")
        self.kpi = NumParam(default=25.0, tex_name="K_{PI}", unit="%",
                            info="ZIP active constant-current percentage")
        self.kqz = NumParam(default=30.0, tex_name="K_{QZ}", unit="%",
                            info="ZIP reactive constant-impedance percentage")
        self.kqi = NumParam(default=30.0, tex_name="K_{QI}", unit="%",
                            info="ZIP reactive constant-current percentage")
        self.kpct = NumParam(default=60.0, tex_name="K_{PCT}", unit="%",
                             info="induction-motor active-power fraction")

        self.fn = NumParam(default=50.0, info="rated frequency", tex_name="f")
        self.rs = NumParam(default=0.08, z=True, non_zero=True,
                           tex_name="r_s", info="stator resistance")
        self.rr = NumParam(default=0.03, z=True, non_zero=True,
                           tex_name="r_r", info="rotor resistance")
        self.xs = NumParam(default=0.18, z=True, non_zero=True,
                           tex_name="x_s", info="stator reactance")
        self.xr = NumParam(default=0.12, z=True, non_zero=True,
                           tex_name="x_r", info="rotor reactance")
        self.xm = NumParam(default=3.5, z=True, non_zero=True,
                           tex_name="x_m", info="magnetizing reactance")
        self.Tj = NumParam(default=2.0, non_zero=True,
                           tex_name="T_J", info="rotor inertia time constant")
        self.alpha = NumParam(default=0.85, tex_name=r"\alpha",
                              info="quadratic mechanical torque coefficient")
        self.beta = NumParam(default=0.0, tex_name=r"\beta",
                             info="linear mechanical torque coefficient")
        self.vmin = NumParam(default=0.60, tex_name="V_{min}", non_zero=True,
                             info="voltage below which static ZIP falls back to impedance")


class CLMModel(Model):
    """Composite-load equations."""

    def __init__(self, system, config):
        Model.__init__(self, system, config)
        self.group = "DynLoad"
        self.flags.tds = True

        self.bus = ExtParam(model="PQ", src="bus", indexer=self.pq,
                            export=False, info="bus of the replaced PQ load")
        self.p0 = ExtService(model="PQ", src="Ppf", indexer=self.pq,
                             tex_name="P_0", info="power-flow active load")
        self.q0 = ExtService(model="PQ", src="Qpf", indexer=self.pq,
                             tex_name="Q_0", info="power-flow reactive load")
        self.v0 = ExtService(model="Bus", src="v", indexer=self.bus,
                             tex_name="V_0", info="initial bus voltage")
        self.a0 = ExtService(model="Bus", src="a", indexer=self.bus,
                             tex_name=r"\theta_0", info="initial bus angle")

        self.kpp = ConstService(v_str="100 - kpz - kpi", tex_name="K_{PP}")
        self.kqp = ConstService(v_str="100 - kqz - kqi", tex_name="K_{QP}")
        self.kp_sum = ConstService(v_str="kpz + kpi + kpp", tex_name="K_{Psum}")
        self.kq_sum = ConstService(v_str="kqz + kqi + kqp", tex_name="K_{Qsum}")
        self.kp_check = InitChecker(u=self.kp_sum, equal=100.0,
                                    info="ZIP active fractions sum to 100")
        self.kq_check = InitChecker(u=self.kq_sum, equal=100.0,
                                    info="ZIP reactive fractions sum to 100")

        self.rpz = ConstService(v_str="u * kpz / 100", tex_name="r_{PZ}")
        self.rpi = ConstService(v_str="u * kpi / 100", tex_name="r_{PI}")
        self.rpp = ConstService(v_str="u * kpp / 100", tex_name="r_{PP}")
        self.rqz = ConstService(v_str="u * kqz / 100", tex_name="r_{QZ}")
        self.rqi = ConstService(v_str="u * kqi / 100", tex_name="r_{QI}")
        self.rqp = ConstService(v_str="u * kqp / 100", tex_name="r_{QP}")
        self.rmot = ConstService(v_str="u * kpct / 100", tex_name="r_m")

        self.pmot0 = ConstService(v_str="p0 * rmot", tex_name="P_{m0}")
        self.pzip0 = ConstService(v_str="p0 * (1 - rmot)", tex_name="P_{zip0}")

        self.wb = ConstService(v_str="2 * pi * fn", tex_name=r"\omega_b")
        self.ident = ConstService(v_str="0.4", tex_name="I_{dent}")
        self.smb = ConstService(v_str="pmot0 / (ident * v0)", tex_name="S_{mb}")
        self.x1 = ConstService(v_str="xs + xm", tex_name="x_1")
        self.x2 = ConstService(v_str="xs + xm * xr / (xm + xr)", tex_name="x_2")
        self.Td0 = ConstService(v_str="(xm + xr) / rr", tex_name="T'_{d0}")
        self.den = ConstService(v_str="rs*rs + x2*x2", tex_name="D")

        self.xrm = ConstService(v_str="xr + xm", tex_name="x_{rm}")
        self.xsm = ConstService(v_str="xs + xm", tex_name="x_{sm}")
        self.xp = ConstService(v_str="xr*xs + xs*xm + xr*xm", tex_name="x_p")
        self.a1 = ConstService(v_str="rs*rs + xsm*xsm", tex_name="a_1")
        self.b1 = ConstService(v_str="2 * rs * xm*xm", tex_name="b_1")
        self.c1 = ConstService(v_str="xp*xp + rs*rs*xrm*xrm", tex_name="c_1")
        self.a2 = ConstService(v_str="a1 * ident / (v0 + 1e-6) - rs", tex_name="a_2")
        self.b2 = ConstService(v_str="b1 * ident / (v0 + 1e-6) - xm*xm", tex_name="b_2")
        self.c2 = ConstService(v_str="c1 * ident / (v0 + 1e-6) - rs*xrm*xrm", tex_name="c_2")
        self.disc = ConstService(v_str="b2*b2 - 4*a2*c2", tex_name=r"\Delta")
        self.requiv = ConstService(v_str="(-b2 + sqrt(disc)) / (2*a2)",
                                   tex_name="R_{eq}")
        self.slip0 = ConstService(v_str="rr / requiv", tex_name="s_0")
        self.qm00 = ConstService(
            v_str="v0*v0 * (xsm*requiv*requiv + xp*xrm) / "
                  "(a1*requiv*requiv + b1*requiv + c1)",
            tex_name="Q_{m,base0}",
        )
        self.qmot0 = ConstService(v_str="qm00 * smb", tex_name="Q_{m0}")
        self.qzip0 = ConstService(v_str="Indicator(kpct < 99.999) * (q0 - qmot0)",
                                  tex_name="Q_{zip0}")
        self.qinit_err = ConstService(v_str="qmot0 + qzip0 - q0",
                                      tex_name=r"\Delta Q_{0}")
        self.qinit_check = InitChecker(
            u=self.qinit_err,
            equal=0.0,
            error_out=True,
            info="initial Q mismatch after CLM replacement",
        )

        self.a3 = ConstService(v_str="rs - slip0 * Td0 * x2", tex_name="a_3")
        self.b3 = ConstService(v_str="x1 + slip0 * Td0 * rs", tex_name="b_3")
        self.winit = ConstService(v_str="(x1 - x2) / (a3*a3 + b3*b3)",
                                  tex_name="w_{init}")
        self.vd0 = ConstService(v_str="v0 * cos(a0)", tex_name="V_{d0}")
        self.vq0 = ConstService(v_str="v0 * sin(a0)", tex_name="V_{q0}")
        self.ed0 = ConstService(v_str="winit * (b3*vd0 - a3*vq0)", tex_name="E'_{d0}")
        self.eq0 = ConstService(v_str="winit * (a3*vd0 + b3*vq0)", tex_name="E'_{q0}")
        self.id0 = ConstService(v_str="(rs*(vd0 - ed0) + x2*(vq0 - eq0)) / den",
                                tex_name="I_{d0}")
        self.iq0 = ConstService(v_str="(rs*(vq0 - eq0) - x2*(vd0 - ed0)) / den",
                                tex_name="I_{q0}")
        self.te0 = ConstService(v_str="ed0*id0 + eq0*iq0", tex_name=r"\tau_{e0}")
        self.c0 = ConstService(
            v_str="1 - alpha * (1 - slip0)**2 - beta * (1 - slip0)",
            tex_name="c_0",
        )
        self.mk1 = ConstService(
            v_str="te0 / (alpha * (1 - slip0)**2 + beta * (1 - slip0) + c0)",
            tex_name="M_{k1}",
        )

        self.a = ExtAlgeb(model="Bus", src="a", indexer=self.bus,
                          tex_name=r"\theta", ename="P", tex_ename="P",
                          e_str="pclm")
        self.v = ExtAlgeb(model="Bus", src="v", indexer=self.bus,
                          tex_name="V", ename="Q", tex_ename="Q",
                          e_str="qclm")
        self.vlow = Limiter(u=self.v, lower=self.vmin, upper=999.0)

        self.vd = Algeb(info="d-axis voltage", tex_name="V_d",
                        v_str="v * cos(a)",
                        e_str="v * cos(a) - vd")
        self.vq = Algeb(info="q-axis voltage", tex_name="V_q",
                        v_str="v * sin(a)",
                        e_str="v * sin(a) - vq")

        self.ed = State(info="motor transient d-axis voltage", tex_name="E'_d",
                        v_str="ed0",
                        e_str="wb * (slip * eq - (ed + (x1 - x2) * Iq) / Td0)",
                        diag_eps=True)
        self.eq = State(info="motor transient q-axis voltage", tex_name="E'_q",
                        v_str="eq0",
                        e_str="wb * (-slip * ed - (eq - (x1 - x2) * Id) / Td0)",
                        diag_eps=True)
        self.slip = State(info="motor slip", tex_name="s",
                          v_str="slip0",
                          e_str="tm - te",
                          t_const=self.Tj,
                          diag_eps=True)

        self.Id = Algeb(tex_name="I_d", v_str="id0", diag_eps=True,
                        e_str="rs*(vd - ed) + x2*(vq - eq) - den*Id")
        self.Iq = Algeb(tex_name="I_q", v_str="iq0", diag_eps=True,
                        e_str="rs*(vq - eq) - x2*(vd - ed) - den*Iq")
        self.pmot = Algeb(tex_name="P_m", v_str="pmot0",
                          e_str="smb * (vd * Id + vq * Iq) - pmot")
        self.qmot = Algeb(tex_name="Q_m", v_str="qmot0",
                          e_str="smb * (vq * Id - vd * Iq) - qmot")
        self.te = Algeb(tex_name=r"\tau_e", v_str="te0",
                        e_str="ed * Id + eq * Iq - te")
        self.tm = Algeb(tex_name=r"\tau_m", v_str="te0",
                        e_str="mk1 * (alpha * (1 - slip)**2 + beta * (1 - slip) + c0) - tm")

        self.pzip_vmin = ConstService(
            v_str="pzip0 * (kpp/100 + kpi/100 * vmin/v0 + kpz/100 * vmin*vmin/(v0*v0))",
            tex_name="P_{zip,vmin}",
        )
        self.qzip_vmin = ConstService(
            v_str="qzip0 * (kqp/100 + kqi/100 * vmin/v0 + kqz/100 * vmin*vmin/(v0*v0))",
            tex_name="Q_{zip,vmin}",
        )
        self.pzip = Algeb(tex_name="P_{zip}", v_str="pzip0",
                          e_str="vlow_zi * pzip0 * (kpp/100 + kpi/100 * v/v0 + "
                                "kpz/100 * v*v/(v0*v0)) + "
                                "vlow_zl * pzip_vmin * v*v/(vmin*vmin) - pzip")
        self.qzip = Algeb(tex_name="Q_{zip}", v_str="qzip0",
                          e_str="vlow_zi * qzip0 * (kqp/100 + kqi/100 * v/v0 + "
                                "kqz/100 * v*v/(v0*v0)) + "
                                "vlow_zl * qzip_vmin * v*v/(vmin*vmin) - qzip")
        self.pclm = Algeb(tex_name="P_{clm}", v_str="p0",
                          e_str="pmot + pzip - pclm")
        self.qclm = Algeb(tex_name="Q_{clm}", v_str="q0",
                          e_str="qmot + qzip - qclm")

    def v_numeric(self, **kwargs):
        """Disable the referenced static PQ loads after CLM initialization."""

        self.system.groups["StaticLoad"].set(src="u", idx=self.pq.v, attr="v", value=0)


class CLM(CLMData, CLMModel):
    """ZIP plus induction-motor composite load.

    Parameters ``kpz``, ``kpi``, ``kpp`` and ``kpct`` partition active power.
    ``kpct`` is the motor active-power fraction; ``kpp`` is inferred as the
    remainder. Parameters ``kqz``, ``kqi`` and ``kqp`` partition the static
    reactive load, with ``kqp`` inferred as the remainder.
    """

    def __init__(self, system, config):
        CLMData.__init__(self)
        CLMModel.__init__(self, system, config)
