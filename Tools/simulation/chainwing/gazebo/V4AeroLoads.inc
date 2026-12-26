// Apply sectional aerodynamic loads and the six electromechanical rotor wrenches.
void LegacyGround::applyLoads(const Vec3 &wind, gz::sim::EntityComponentManager &ecm,
                              AeroDomain &domain)
{
    Flaps flaps;
    for (int i = 0; i < 10; ++i) {
        flaps[i] = Rad * actuators_.applied[frozen::Servo[i] - 1];
    }
    MotorVector duty{}, axial{};
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const auto &body = body_[RigidLink[frozen::MotorBody[i]-1]];
        const Vec3 axis = body.R * vectorAt(frozen::MotorAxis, i);
        const Vec3 offset = body.R * motorArm_[i];
        duty[i] = actuators_.applied[frozen::Motor[i]-1];
        axial[i] = axis.dot(body.v + body.w.cross(offset) - wind);
    }
    const auto &motor = propulsion_.step(duty, axial);
    const Aero aero(flaps, aeroGrid_, motor.busCurrent / 80.);
    nativeWrenches_.setZero();
    for (int z = 0; z < 10; ++z) {
        const int b = ZoneSegment[z], j = frozen::ZoneFlex[z] - 1;
        const auto &link = body_[b];
        if (j < 0) {
            const Vec3 offset = link.R * aeroOffset_[z];
            const Vec3 v = link.v + link.w.cross(offset) - wind;
            const Wrench w = aero.station(z, 1, v, link.w, link.R, &domain);
            nativeWrenches_.col(z) = w;
            links_[b].AddWorldWrench(ecm, gzVector(w.head<3>()),
                gzVector(w.tail<3>() + offset.cross(w.head<3>())));
            continue;
        }

        const Eigen::Map<const Mat3> U(frozen::UParent.data() + 9 * j);
        Generalized nu;
        nu << link.v, link.w, shapeRate_;
        Station mid;
        mid.r = link.r;
        mid.R = link.R * U;
        mid.Jv.leftCols<3>().setIdentity();
        mid.Jw.middleCols<3>(3).setIdentity();
        for (int i = 0; i < 3; ++i) {
            const Station s = i == 1 ? mid : arcFromMidpoint(mid, shape_.segment<3>(3 * j),
                shapeRate_.segment<3>(3 * j), j, Nodes[i], nu, frozen::FlexLength[j]);
            const Wrench w = aero.station(z, i, s.Jv * nu - wind, s.Jw * nu, s.R * U.transpose(), &domain);
            nativeWrenches_.col(z) += w;
            nativeWrenches_.col(z).tail<3>() += (s.r - link.r).cross(w.head<3>());
        }
        links_[b].AddWorldWrench(ecm, gzVector(nativeWrenches_.col(z).head<3>()),
                                    gzVector(nativeWrenches_.col(z).tail<3>()));
    }

    for (int i = 0; i < 6; ++i) {
        const int b = RigidLink[frozen::MotorBody[i] - 1];
        const auto &link = body_[b];
        const Vec3 axis = link.R * vectorAt(frozen::MotorAxis, i);
        const Vec3 force = motor.thrust[i] * axis;
        const Vec3 torque = (link.R * motorArm_[i]).cross(force) + motor.torque[i] * axis;
        links_[b].AddWorldWrench(ecm, gzVector(force), gzVector(torque));
    }
}
