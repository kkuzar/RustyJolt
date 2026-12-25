// RustyJolt (https://github.com/kkuzar/RustyJolt), ported from Jolt Physics (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

//! Reads the assets of Jolt and writes them again, with equal bytes. The files are of old versions, so these are not
//! the attributes of today.

use rustyjolt_math::*;
use rustyjolt_stream::*;
use std::sync::Arc;

type Ref<T> = Option<Arc<T>>;

macro_rules! class {
    ($type:ident $name:literal $(: $base:ident)? {
        $(..$parent:ident: $parent_type:ty,)? $($field:ident $attribute:literal: $t:ty),* $(,)?
    }) => {
        #[derive(Default)]
        struct $type {
            $($parent: $parent_type,)?
            $($field: $t),*
        }
        $(impl $base for $type {})?
        rtti!($type, $name $(: dyn $base)? { $(..$parent,)? $($attribute: $field),* });
    };
}

macro_rules! abstract_class {
    ($name:ident $text:literal $({ ..$base:ident })?) => {
        trait $name: SerializableObject {}
        rtti!(dyn $name, $text $({ ..$base })?);
    };
}

abstract_class!(GroupFilter "GroupFilter");
abstract_class!(PhysicsMaterial "PhysicsMaterial");
abstract_class!(ShapeSettings "ShapeSettings" { ..ShapeBase });
abstract_class!(TwoBodyConstraintSettings "TwoBodyConstraintSettings" { ..ConstraintBase });

class!(ShapeBase "ShapeSettings" { user_data "mUserData": u32 });
class!(ConstraintBase "TwoBodyConstraintSettings" { size "mDrawConstraintSize": f32 });
class!(PhysicsScene "PhysicsScene" { bodies "mBodies": Vec<BodyCreationSettings> });
class!(BodyCreationSettings "BodyCreationSettings" {
    position "mPosition": Vec3, rotation "mRotation": Quat, shape "mShape": Ref<dyn ShapeSettings>,
    group "mCollisionGroup": CollisionGroup, layer "mObjectLayer": u32, motion "mMotionType": u32,
    allow "mAllowDynamicOrKinematic": bool, quality "mMotionQuality": u32, sleeping "mAllowSleeping": bool,
    friction "mFriction": f32, restitution "mRestitution": f32, linear "mLinearDamping": f32,
    angular "mAngularDamping": f32, max_linear "mMaxLinearVelocity": f32, max_angular "mMaxAngularVelocity": f32,
    gravity "mGravityFactor": f32, mass_type "mOverrideMassProperties": u32,
    mass "mMassPropertiesOverride": MassProperties,
});
class!(CollisionGroup "CollisionGroup" {
    filter "mGroupFilter": Ref<dyn GroupFilter>, group "mGroupID": u32, sub_group "mSubGroupID": u32,
});
class!(MassProperties "MassProperties" { mass "mMass": f32, inertia "mInertia": Mat44 });
class!(IndexedTriangle "IndexedTriangle" { idx "mIdx": [u32; 3], material "mMaterialIndex": u32 });
class!(MeshShapeSettings "MeshShapeSettings": ShapeSettings {
    ..base: ShapeBase, vertices "mTriangleVertices": Vec<Float3>, triangles "mIndexedTriangles": Vec<IndexedTriangle>,
    materials "mMaterials": Vec<Ref<dyn PhysicsMaterial>>,
});
class!(HeightFieldShapeSettings "HeightFieldShapeSettings": ShapeSettings {
    ..base: ShapeBase, samples "mHeightSamples": Vec<f32>, offset "mOffset": Vec3, scale "mScale": Vec3,
    count "mSampleCount": u32, indices "mMaterialIndices": Vec<u8>,
    materials "mMaterials": Vec<Ref<dyn PhysicsMaterial>>,
});
class!(StaticCompoundShapeSettings "StaticCompoundShapeSettings": ShapeSettings {
    ..base: ShapeBase, shapes "mSubShapes": Vec<SubShapeSettings>,
});
class!(SubShapeSettings "CompoundShapeSettings::SubShapeSettings" {
    shape "mShape": Ref<dyn ShapeSettings>, position "mPosition": Vec3, rotation "mRotation": Quat,
    user_data "mUserData": u32,
});
class!(ScaledShapeSettings "ScaledShapeSettings": ShapeSettings {
    ..base: ShapeBase, inner "mInnerShape": Ref<dyn ShapeSettings>, scale "mScale": Vec3,
});
class!(ConvexBase "ConvexShapeSettings" {
    ..base: ShapeBase, density "mDensity": f32, material "mMaterial": Ref<dyn PhysicsMaterial>,
});
class!(ConvexHullShapeSettings "ConvexHullShapeSettings": ShapeSettings {
    ..base: ConvexBase, points "mPoints": Vec<Vec3>, radius "mMaxConvexRadius": f32,
    error "mMaxErrorConvexRadius": f32, tolerance "mHullTolerance": f32,
});
class!(BoxShapeSettings "BoxShapeSettings": ShapeSettings {
    ..base: ConvexBase, half_extent "mHalfExtent": Vec3, radius "mConvexRadius": f32,
});
class!(CapsuleShapeSettings "CapsuleShapeSettings": ShapeSettings {
    ..base: ConvexBase, radius "mRadius": f32, half_height "mHalfHeightOfCylinder": f32,
});
class!(TaperedCapsuleShapeSettings "TaperedCapsuleShapeSettings": ShapeSettings {
    ..base: ConvexBase, half_height "mHalfHeightOfTaperedCylinder": f32, top "mTopRadius": f32,
    bottom "mBottomRadius": f32,
});
class!(PhysicsMaterialSimple "PhysicsMaterialSimple": PhysicsMaterial {
    name "mDebugName": String, color "mDebugColor": Color,
});
class!(RagdollSettings "RagdollSettings" { skeleton "mSkeleton": Ref<Skeleton>, parts "mParts": Vec<Part> });
class!(Skeleton "Skeleton" { joints "mJoints": Vec<Joint> });
class!(Joint "Skeleton::Joint" { name "mName": String, parent "mParentName": String });
class!(Part "RagdollSettings::Part" {
    ..base: BodyCreationSettings, to_parent "mToParent": Ref<dyn TwoBodyConstraintSettings>,
});
class!(GroupFilterTable "GroupFilterTable": GroupFilter { count "mNumSubGroups": u32, table "mTable": Vec<u8> });
class!(MotorSettings "MotorSettings" {
    frequency "mFrequency": f32, damping "mDamping": f32, min_force "mMinForceLimit": f32,
    max_force "mMaxForceLimit": f32, min_torque "mMinTorqueLimit": f32, max_torque "mMaxTorqueLimit": f32,
});
class!(SwingTwistConstraintSettings "SwingTwistConstraintSettings": TwoBodyConstraintSettings {
    ..base: ConstraintBase, position1 "mPosition1": Vec3, twist1 "mTwistAxis1": Vec3, plane1 "mPlaneAxis1": Vec3,
    position2 "mPosition2": Vec3, twist2 "mTwistAxis2": Vec3, plane2 "mPlaneAxis2": Vec3,
    normal "mNormalHalfConeAngle": f32, plane "mPlaneHalfConeAngle": f32, min "mTwistMinAngle": f32,
    max "mTwistMaxAngle": f32, friction "mMaxFrictionTorque": f32, swing "mSwingMotorSettings": MotorSettings,
    twist "mTwistMotorSettings": MotorSettings,
});

fn factory() -> Factory {
    let mut factory = Factory::default();
    for rtti in [
        PhysicsScene::RTTI,
        MeshShapeSettings::RTTI,
        HeightFieldShapeSettings::RTTI,
        StaticCompoundShapeSettings::RTTI,
        ScaledShapeSettings::RTTI,
        ConvexHullShapeSettings::RTTI,
        BoxShapeSettings::RTTI,
        CapsuleShapeSettings::RTTI,
        TaperedCapsuleShapeSettings::RTTI,
        PhysicsMaterialSimple::RTTI,
        RagdollSettings::RTTI,
        GroupFilterTable::RTTI,
        SwingTwistConstraintSettings::RTTI,
    ] {
        assert!(factory.register(rtti));
    }
    factory
}

fn asset(name: &str) -> Vec<u8> {
    std::fs::read(format!("{}/../../third_party/JoltPhysics/Assets/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn write(object: &dyn SerializableObject, stream_type: EStreamType) -> Vec<u8> {
    let mut bytes = Vec::new();
    write_object(object, stream_type, &mut bytes).unwrap();
    bytes
}

#[test]
fn terrain() {
    for name in ["terrain1.bof", "terrain2.bof"] {
        let file = asset(name);
        let start = std::time::Instant::now();
        let scene: Arc<PhysicsScene> = read_object(&file, &factory()).unwrap();
        println!("{name}: {} bodies in {:?}", scene.bodies.len(), start.elapsed());
        assert!(!scene.bodies.is_empty() && scene.bodies.iter().all(|body| body.shape.is_some()));
        assert!(write(&*scene, EStreamType::Binary) == file, "{name}");
        // And through text
        let text = write(&*scene, EStreamType::Text);
        let start = std::time::Instant::now();
        let scene: Arc<PhysicsScene> = read_object(&text, &factory()).unwrap();
        println!("{name}: {} bytes of text in {:?}", text.len(), start.elapsed());
        assert!(write(&*scene, EStreamType::Binary) == file, "{name} as text");
    }
}

#[test]
fn human() {
    // C++ writes \r\n on each platform. Git stores the file with \n, and gives it \r\n again only on Windows
    let file = String::from_utf8(asset("Human.tof")).unwrap().replace("\r\n", "\n").replace('\n', "\r\n");
    let ragdoll: Arc<RagdollSettings> = read_object(file.as_bytes(), &factory()).unwrap();
    assert_eq!(ragdoll.parts.len(), 23);
    assert!(ragdoll.parts[1..].iter().all(|part| part.to_parent.is_some()));
    let text = String::from_utf8(write(&*ragdoll, EStreamType::Text)).unwrap();
    assert_eq!(text.lines().zip(file.lines()).find(|(a, b)| a != b), None);
    assert!(text == file);
}
