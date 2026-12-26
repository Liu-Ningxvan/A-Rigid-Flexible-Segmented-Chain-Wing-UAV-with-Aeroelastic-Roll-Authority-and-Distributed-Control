// Imported from the frozen Xin0 v4 source.
bool LegacyGround::getBodies(const gz::sim::EntityComponentManager &ecm)
{
    for (std::size_t i = 0; i < links_.size(); ++i) {
        const auto pose = links_[i].WorldPose(ecm);
        const auto v = links_[i].WorldLinearVelocity(ecm);
        const auto w = links_[i].WorldAngularVelocity(ecm);
        if (!pose || !v || !w) {
            return false;
        }
        body_[i].r = vector(pose->Pos());
        body_[i].R = rotation(pose->Rot()) * FluToFrd;
        body_[i].v = vector(*v);
        body_[i].w = vector(*w);
    }
    return true;
}

void LegacyGround::resetFlaps(gz::sim::EntityComponentManager &ecm)
{
    for (int i = 0; i < 10; ++i) {
        servos_[i].ResetPosition(ecm, {Rad * actuators_.applied[frozen::Servo[i] - 1]});
    }
}

void LegacyGround::senseFlexible()
{
    for (int j = 0; j < 4; ++j) {
        const int p = RigidLink[FlexParent[j]], b = FlexLink[j], c = RigidLink[j + 1];
        const Eigen::Map<const Mat3> U(frozen::UParent.data() + 9 * j);
        const Mat3 parent = body_[p].R * U, beam = body_[b].R * U, tip = body_[c].R * U;
        shape_.segment<3>(3 * j) = materialAngles(parent.transpose() * tip);
        shapeRate_.segment<3>(3 * j) = materialRates(shape_.segment<3>(3 * j),
            parent.transpose() * (body_[c].w - body_[p].w));
        halfRotation_[2*j] = rotationVector(parent.transpose() * beam);
        halfRotation_[2*j+1] = rotationVector(beam.transpose() * tip);
        halfRate_[2*j] = parent.transpose() * (body_[b].w - body_[p].w);
        halfRate_[2*j+1] = beam.transpose() * (body_[c].w - body_[b].w);
    }
}

void LegacyGround::applyElastic(gz::sim::EntityComponentManager &ecm) const
{
    const Eigen::Map<const Eigen::Matrix<double, 12, 12>> K(frozen::Ka.data()), D(frozen::Da.data());
    for (int j = 0; j < 4; ++j) {
        const std::array<int, 3> edge{RigidLink[FlexParent[j]], FlexLink[j], RigidLink[j + 1]};
        const Eigen::Map<const Mat3> U(frozen::UParent.data() + 9 * j);
        for (int end = 0; end < 2; ++end) {
            const int p = edge[end], c = edge[end + 1], h = 2 * j + end;
            const Vec3 torque = -2. * (body_[p].R * U) * (K.block<3, 3>(3 * j, 3 * j) *
                (halfRotation_[h] - .5 * vectorAt(frozen::Rest, j)) + D.block<3, 3>(3 * j, 3 * j) * halfRate_[h]);
            links_[c].AddWorldWrench(ecm, gz::math::Vector3d::Zero, gzVector(torque));
            links_[p].AddWorldWrench(ecm, gz::math::Vector3d::Zero, gzVector(-torque));
        }
    }
}
