//----------------------------------------------------------------------------------------------------
// File: gtfo.hpp
// Desc: Main header file for including the gtfo library 
//----------------------------------------------------------------------------------------------------
#pragma once

#include "../Core/Utils/ClosestVector.hpp"
#include "../Core/Utils/Constants.hpp"
#include "../Core/Utils/Comparisons.hpp"
#include "../Core/Utils/Functions.hpp"
#include "../Core/Utils/Containers.hpp"
#include "../Core/Utils/CaptureDistance.hpp"

#include "../Core/Models/PointMassFirstOrder.hpp"
#include "../Core/Models/PointMassSecondOrder.hpp"
#include "../Core/Models/RotationSecondOrder.hpp"
#include "../Core/Models/RigidBodySecondOrder.hpp"
#include "../Core/Models/HomingModel.hpp"
#include "../Core/Models/ReachModel.hpp"
#include "../Core/Models/ConstantVelocityModel.hpp"
#include "../Core/Models/RandomPositions.hpp"

#if __has_include(<mujoco/mujoco.h>)
    #include "../Core/Models/Mujoco/MujocoModel.hpp"
#endif

#include "../Core/Bounds/NormBound.hpp"
#include "../Core/Bounds/RectangleBound.hpp"

#include "../Core/Containers/DynamicsVector.hpp"
#include "../Core/Containers/DynamicsSelector.hpp"

#include "../Core/Filters/DiscreteTimeFilter.hpp"
#include "../Core/Filters/ButterworthLowPassFilter.hpp"
#include "../Core/Filters/RateLimiter.hpp"

#include "../Collision/ManipulatorPoints.hpp"
#include "../Collision/SceneTunnel.hpp"
#include "../Collision/VirtualTunnel.hpp"
#include "../Collision/Obstacle.hpp"


#include "../Constraints/ManifoldConstraints.hpp"
#include "../Constraints/CARG.hpp"

#include "../Constraints/ElasticCapture.hpp"
#include "../Constraints/CircularTunnelConstraint.hpp"
