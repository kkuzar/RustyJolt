// Made by `cargo xtask wgsl` with slangc 2026.24.2 from third_party/JoltPhysics/Jolt/Shaders/HairCalculateCollisionPlanes.hlsl. Do not change it.
// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT
struct SLANG_ParameterGroup_gContext_std140_0
{
    @align(16) cNumStrands : u32,
    @align(4) cNumVertices : u32,
    @align(8) cNumGridPoints : u32,
    @align(4) cNumRenderVertices : u32,
    @align(16) cGridSizeMin2 : vec3<u32>,
    @align(4) cTwoDivDeltaTime : f32,
    @align(16) cGridSizeMin1 : vec3<f32>,
    @align(4) cDeltaTime : f32,
    @align(16) cGridOffset : vec3<f32>,
    @align(4) cHalfDeltaTime : f32,
    @align(16) cGridScale : vec3<f32>,
    @align(4) cInvDeltaTimeSq : f32,
    @align(16) cSubStepGravity : vec3<f32>,
    @align(4) cNumSkinVertices : u32,
    @align(16) cGridStride : vec3<u32>,
    @align(4) cNumSkinWeightsPerVertex : u32,
    @align(16) cDeltaTransform : array<vec4<f32>, i32(4)>,
    @align(16) cScalpToHead : array<vec4<f32>, i32(4)>,
    @align(16) cDeltaTransformQuat : vec4<f32>,
};

@binding(0) @group(0) var<uniform> gContext : SLANG_ParameterGroup_gContext_std140_0;
struct JPH_HairPosition_std430_0
{
    @align(4) mPosition_x_0 : f32,
    @align(4) mPosition_y_0 : f32,
    @align(4) mPosition_z_0 : f32,
    @align(4) mRotation_x_0 : f32,
    @align(4) mRotation_y_0 : f32,
    @align(4) mRotation_z_0 : f32,
    @align(4) mRotation_w_0 : f32,
};

@binding(2) @group(0) var<storage, read> gPositions : array<JPH_HairPosition_std430_0>;

@binding(5) @group(0) var<storage, read> gShapeIndices : array<u32>;

@binding(3) @group(0) var<storage, read> gShapePlanes : array<vec4<f32>>;

@binding(4) @group(0) var<storage, read> gShapeVertices_mData_0 : array<f32>;

struct JPH_HairCollisionPlane_std430_0
{
    @align(4) mPlane_x_0 : f32,
    @align(4) mPlane_y_0 : f32,
    @align(4) mPlane_z_0 : f32,
    @align(4) mPlane_w_0 : f32,
    @align(4) mShapeIndex_0 : u32,
};

@binding(6) @group(0) var<storage, read_write> gCollisionPlanes : array<JPH_HairCollisionPlane_std430_0>;

fn JPH_HairPosition_mPosition_get_0( this_0 : ptr<function, JPH_HairPosition_std430_0>) -> vec3<f32>
{
    return vec3<f32>((*this_0).mPosition_x_0, (*this_0).mPosition_y_0, (*this_0).mPosition_z_0);
}

fn JPH_PlaneSignedDistance_0( inPlane_0 : vec4<f32>,  inPoint_0 : vec3<f32>) -> f32
{
    return dot(inPoint_0, inPlane_0.xyz) + inPlane_0.w;
}

fn JPH_PlaneGetNormal_0( inPlane_1 : vec4<f32>) -> vec3<f32>
{
    return inPlane_1.xyz;
}

fn JPH_GetClosestPointOnLine_0( inA_0 : vec3<f32>,  inAB_0 : vec3<f32>) -> vec3<f32>
{
    return inA_0 + vec3<f32>(clamp(- dot(inA_0, inAB_0) / dot(inAB_0, inAB_0), 0.0f, 1.0f)) * inAB_0;
}

fn JPH_PlaneFromPointAndNormal_0( inPoint_1 : vec3<f32>,  inNormal_0 : vec3<f32>) -> vec4<f32>
{
    return vec4<f32>(inNormal_0, - dot(inNormal_0, inPoint_1));
}

struct JPH_HairCollisionPlane_0
{
     mPlane_x_0 : f32,
     mPlane_y_0 : f32,
     mPlane_z_0 : f32,
     mPlane_w_0 : f32,
     mShapeIndex_0 : u32,
};

fn JPH_Float3Buffer_operatorx5Bx5D_get_0( _S1 : u32) -> vec3<f32>
{
    var i_0 : u32 = u32(3) * _S1;
    return vec3<f32>(gShapeVertices_mData_0[i_0], gShapeVertices_mData_0[i_0 + u32(1)], gShapeVertices_mData_0[i_0 + u32(2)]);
}

@compute
@workgroup_size(64, 1, 1)
fn main(@builtin(global_invocation_id) tid_0 : vec3<u32>)
{
    var vtx_0 : u32 = tid_0.x + gContext.cNumStrands;
    if((vtx_0 >= (gContext.cNumVertices)))
    {
        return;
    }
    var _S2 : JPH_HairPosition_std430_0 = gPositions[vtx_0];
    var _S3 : vec3<f32> = JPH_HairPosition_mPosition_get_0(&(_S2));
    var collision_plane_0 : JPH_HairCollisionPlane_0;
    collision_plane_0.mPlane_x_0 = 1.0f;
    collision_plane_0.mPlane_y_0 = 0.0f;
    collision_plane_0.mPlane_z_0 = 0.0f;
    collision_plane_0.mPlane_w_0 = 1.0e+06f;
    collision_plane_0.mShapeIndex_0 = u32(0);
    var largest_penetration_0 : f32 = -1.0e+06f;
    var current_idx_0 : u32 = u32(0);
    var current_plane_0 : u32 = u32(0);
    var current_shape_idx_0 : u32 = u32(0);
    loop
    {
        const _S4 : vec3<f32> = vec3<f32>(0.0f, 0.0f, 0.0f);
        var _S5 : u32 = current_idx_0 + u32(1);
        var nf_0 : u32 = gShapeIndices[current_idx_0];
        if(nf_0 == u32(0))
        {
            break;
        }
        var max_distance_0 : f32 = -1.0e+06f;
        var max_plane_normal_0 : vec3<f32> = _S4;
        var max_plane_face_info_0 : u32 = u32(0);
        var f_0 : u32 = u32(0);
        var current_idx_1 : u32 = _S5;
        loop
        {
            if((f_0 < nf_0))
            {
            }
            else
            {
                break;
            }
            var _S6 : u32 = current_plane_0 + u32(1);
            var plane_0 : vec4<f32> = gShapePlanes[current_plane_0];
            var distance_0 : f32 = JPH_PlaneSignedDistance_0(plane_0, _S3);
            if((distance_0 > max_distance_0))
            {
                var _S7 : vec3<f32> = JPH_PlaneGetNormal_0(plane_0);
                max_distance_0 = distance_0;
                max_plane_normal_0 = _S7;
                max_plane_face_info_0 = current_idx_1;
            }
            var current_idx_2 : u32 = current_idx_1 + u32(2);
            f_0 = f_0 + u32(1);
            current_plane_0 = _S6;
            current_idx_1 = current_idx_2;
        }
        var _S8 : vec3<f32> = vec3<f32>(- max_distance_0) * max_plane_normal_0;
        var is_outside_0 : bool = (max_distance_0 > 0.0f);
        var penetration_0 : f32;
        var normal_0 : vec3<f32>;
        var closest_point_0 : vec3<f32>;
        var normal_1 : vec3<f32>;
        if(is_outside_0)
        {
            var _S9 : u32 = gShapeIndices[max_plane_face_info_0];
            var vi_end_0 : u32 = gShapeIndices[max_plane_face_info_0 + u32(1)];
            normal_0 = JPH_Float3Buffer_operatorx5Bx5D_get_0(gShapeIndices[vi_end_0 - u32(1)]);
            penetration_0 = 9.99999995904e+11f;
            closest_point_0 = _S8;
            var vi_0 : u32 = _S9;
            loop
            {
                if((vi_0 < vi_end_0))
                {
                }
                else
                {
                    break;
                }
                var _S10 : vec3<f32> = JPH_Float3Buffer_operatorx5Bx5D_get_0(gShapeIndices[vi_0]);
                var p1_p2_0 : vec3<f32> = _S10 - normal_0;
                var p1_pos_0 : vec3<f32> = normal_0 - _S3;
                if(((dot(cross(p1_p2_0, max_plane_normal_0), p1_pos_0)) <= 0.0f))
                {
                    var closest_0 : vec3<f32> = JPH_GetClosestPointOnLine_0(p1_pos_0, p1_p2_0);
                    var distance_sq_0 : f32 = dot(closest_0, closest_0);
                    var closest_point_dist_sq_0 : f32;
                    if((distance_sq_0 < penetration_0))
                    {
                        closest_point_dist_sq_0 = distance_sq_0;
                        normal_1 = closest_0;
                    }
                    else
                    {
                        closest_point_dist_sq_0 = penetration_0;
                        normal_1 = closest_point_0;
                    }
                    penetration_0 = closest_point_dist_sq_0;
                    closest_point_0 = normal_1;
                }
                var vi_1 : u32 = vi_0 + u32(1);
                normal_0 = _S10;
                vi_0 = vi_1;
            }
        }
        else
        {
            closest_point_0 = _S8;
        }
        var normal_2 : vec3<f32> = - closest_point_0;
        var normal_length_0 : f32 = length(normal_2);
        if(is_outside_0)
        {
            penetration_0 = - normal_length_0;
            normal_0 = normal_2;
        }
        else
        {
            var _S11 : vec3<f32> = - normal_2;
            penetration_0 = normal_length_0;
            normal_0 = _S11;
        }
        if((penetration_0 > largest_penetration_0))
        {
            if((normal_length_0 > 0.0f))
            {
                normal_1 = normal_0 / vec3<f32>(normal_length_0);
            }
            else
            {
                normal_1 = max_plane_normal_0;
            }
            var _S12 : vec4<f32> = JPH_PlaneFromPointAndNormal_0(_S3 + closest_point_0, normal_1);
            collision_plane_0.mPlane_x_0 = _S12.x;
            collision_plane_0.mPlane_y_0 = _S12.y;
            collision_plane_0.mPlane_z_0 = _S12.z;
            collision_plane_0.mPlane_w_0 = _S12.w;
            collision_plane_0.mShapeIndex_0 = current_shape_idx_0;
            largest_penetration_0 = penetration_0;
        }
        var current_shape_idx_1 : u32 = current_shape_idx_0 + u32(1);
        current_idx_0 = current_idx_1;
        current_shape_idx_0 = current_shape_idx_1;
    }
    gCollisionPlanes[vtx_0].mPlane_x_0 = collision_plane_0.mPlane_x_0;
    gCollisionPlanes[vtx_0].mPlane_y_0 = collision_plane_0.mPlane_y_0;
    gCollisionPlanes[vtx_0].mPlane_z_0 = collision_plane_0.mPlane_z_0;
    gCollisionPlanes[vtx_0].mPlane_w_0 = collision_plane_0.mPlane_w_0;
    gCollisionPlanes[vtx_0].mShapeIndex_0 = collision_plane_0.mShapeIndex_0;
    return;
}

