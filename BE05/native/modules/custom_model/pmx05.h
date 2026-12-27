#pragma once
#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/ConstraintSolver/btGeneric6DofSpringConstraint.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace pmx05 {
struct Bone { int32_t parent; float position[3]; };
struct Rigid {
    int32_t bone, group, mask, shape, mode;
    float size[3], position[3], rotation[3], mass, linear, angular, restitution, friction;
};
struct Joint {
    int32_t mode, a, b;
    float position[3], rotation[3], linearLow[3], linearHigh[3], angularLow[3], angularHigh[3];
    float springLinear[3], springAngular[3];
};
static_assert(sizeof(Bone) == 16 && sizeof(Rigid) == 76 && sizeof(Joint) == 108, "PMX packet layout");

btVector3 vec(const float* values) {
    return btVector3(values[0], values[1], values[2]);
}

btTransform restBone(const Bone& bone) {
    return btTransform(btQuaternion::getIdentity(), vec(bone.position));
}

btTransform restRigid(const Rigid& body) {
    const btQuaternion x(btVector3(1, 0, 0), body.rotation[0]);
    const btQuaternion y(btVector3(0, 1, 0), body.rotation[1]);
    const btQuaternion z(btVector3(0, 0, 1), body.rotation[2]);
    return btTransform(y * x * z, vec(body.position));
}

btTransform readPose(const float* values) {
    return btTransform(btMatrix3x3(values[0], values[1], values[2], values[3], values[4], values[5],
                                   values[6], values[7], values[8]), vec(values + 9));
}

void writePose(const btTransform& transform, float* values) {
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column)
            values[3 * row + column] = transform.getBasis()[row][column];
        values[9 + row] = transform.getOrigin()[row];
    }
}

template <typename T>
std::vector<T> readRecords(const uint8_t*& source, size_t count) {
    std::vector<T> result(count);
    std::memcpy(result.data(), source, count * sizeof(T));
    source += count * sizeof(T);
    return result;
}

struct Body {
    Rigid definition;
    btTransform offset;
    std::unique_ptr<btCollisionShape> shape;
    std::unique_ptr<btDefaultMotionState> motion;
    std::unique_ptr<btRigidBody> rigid;
};

class Simulation {
public:
    explicit Simulation(const uint8_t* packet)
        : dispatcher(&configuration), world(&dispatcher, &broadphase, &solver, &configuration) {
        const auto counts = readRecords<uint32_t>(packet, 3);
        bones = readRecords<Bone>(packet, counts[0]);
        const auto rigids = readRecords<Rigid>(packet, counts[1]);
        const auto joints = readRecords<Joint>(packet, counts[2]);
        world.setGravity(btVector3(0, -98, 0));
        for (const auto& body : rigids) addBody(body);
        for (const auto& joint : joints) addJoint(joint);
    }

    ~Simulation() {
        for (auto& joint : constraints) world.removeConstraint(joint.get());
        for (auto& body : bodies) world.removeRigidBody(body.rigid.get());
    }

    void step(float dt, const float* input, float* output, bool reset, const btVector3& acceleration) {
        for (auto& body : bodies) {
            const auto& definition = body.definition;
            if (definition.mode == 0 || reset) {
                const auto transform = readPose(input + 12 * boneIndex(definition)) * body.offset;
                body.motion->setWorldTransform(transform);
                if (reset) {
                    body.rigid->setCenterOfMassTransform(transform);
                    body.rigid->setInterpolationWorldTransform(transform);
                    body.rigid->setLinearVelocity(btVector3(0, 0, 0));
                    body.rigid->setAngularVelocity(btVector3(0, 0, 0));
                    body.rigid->clearForces();
                }
            }
        }
        if (!reset) {
            // In the accelerating pelvis frame, loose cloth lags behind the character.
            world.setGravity(btVector3(0, -98, 0) - acceleration);
            world.stepSimulation(dt,0);
        }

        std::memcpy(output, input, bones.size() * 12 * sizeof(float));
        for (const auto& body : bodies) {
            const auto& definition = body.definition;
            if (definition.mode == 0 || definition.bone < 0) continue;
            btTransform transform;
            transform=body.rigid->getWorldTransform();
            transform *= body.offset.inverse();
            if (definition.mode == 2) transform.setOrigin(vec(input + 12 * definition.bone + 9));
            writePose(transform, output + 12 * definition.bone);
        }
    }

private:
    static int boneIndex(const Rigid& body) { return body.bone < 0 ? 0 : body.bone; }

    void addBody(const Rigid& definition) {
        Body body;
        body.definition = definition;
        const btTransform rest = restRigid(definition);
        body.offset = restBone(bones[boneIndex(definition)]).inverse() * rest;
        switch (definition.shape) {
        case 0: body.shape = std::make_unique<btSphereShape>(definition.size[0]); break;
        case 1: body.shape = std::make_unique<btBoxShape>(vec(definition.size)); break;
        case 2: body.shape = std::make_unique<btCapsuleShape>(definition.size[0], definition.size[1]); break;
        }
        const btScalar mass = definition.mode == 0 ? 0 : definition.mass;
        btVector3 inertia(0, 0, 0);
        if (mass != 0) body.shape->calculateLocalInertia(mass, inertia);
        body.motion = std::make_unique<btDefaultMotionState>(rest);
        btRigidBody::btRigidBodyConstructionInfo info(mass, body.motion.get(), body.shape.get(), inertia);
        info.m_linearDamping = definition.linear;
        info.m_angularDamping = definition.angular;
        info.m_restitution = definition.restitution;
        info.m_friction = definition.friction;
        info.m_additionalDamping = true;
        body.rigid = std::make_unique<btRigidBody>(info);
        if(mass>0){body.rigid->setCcdMotionThreshold(.18f);body.rigid->setCcdSweptSphereRadius(.055f);}
        body.rigid->setSleepingThresholds(0.01f, btRadians(0.1f));
        body.rigid->setActivationState(DISABLE_DEACTIVATION);
        if (definition.mode == 0)
            body.rigid->setCollisionFlags(body.rigid->getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
        world.addRigidBody(body.rigid.get(), short(1 << definition.group), short(definition.mask));
        bodies.push_back(std::move(body));
    }

    void addJoint(const Joint& joint) {
        if (joint.a < 0 || joint.b < 0 || joint.a == joint.b) return;
        auto& a = *bodies[joint.a].rigid;
        auto& b = *bodies[joint.b].rigid;
        btMatrix3x3 rotation;
        rotation.setEulerZYX(joint.rotation[0], joint.rotation[1], joint.rotation[2]);
        const btTransform frame(rotation, vec(joint.position));
        auto constraint = std::make_unique<btGeneric6DofSpringConstraint>(
            a, b, a.getWorldTransform().inverse() * frame, b.getWorldTransform().inverse() * frame, true);
        // Match the older Bullet frame convention used by MMD.
        constraint->setUseFrameOffset(false);
        constraint->setLinearLowerLimit(vec(joint.linearLow));
        constraint->setLinearUpperLimit(vec(joint.linearHigh));
        constraint->setAngularLowerLimit(vec(joint.angularLow));
        constraint->setAngularUpperLimit(vec(joint.angularHigh));
        for (int axis = 0; axis < 3; ++axis) {
            if (joint.springLinear[axis] != 0) {
                constraint->enableSpring(axis, true);
                constraint->setStiffness(axis, joint.springLinear[axis]);
            }
            if (joint.springAngular[axis] != 0) {
                constraint->enableSpring(axis + 3, true);
                constraint->setStiffness(axis + 3, joint.springAngular[axis]);
            }
        }
        world.addConstraint(constraint.get());
        constraints.push_back(std::move(constraint));
    }

    btDefaultCollisionConfiguration configuration;
    btCollisionDispatcher dispatcher;
    btDbvtBroadphase broadphase;
    btSequentialImpulseConstraintSolver solver;
    btDiscreteDynamicsWorld world;
    std::vector<Bone> bones;
    std::vector<Body> bodies;
    std::vector<std::unique_ptr<btGeneric6DofSpringConstraint>> constraints;
};
}

