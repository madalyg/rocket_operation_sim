/**
 * @file Spacecraft.cpp
 * @brief Implementation of the Spacecraft class. Uses the dynamic constraints of a rocket,
 *       including variable fuel mass depletion rate and thrust direction.
 * @author Madaly G
 * @date 2026-09-13
 */

#include "Spacecraft.hpp"
#include <algorithm> // For std::clamp
#include <iostream>
#include <stdexcept>

const double G0 = 9.80665; // Earth gravity constant in m/s^2

Spacecraft::Spacecraft(double dry_mass, double initial_fuel, double max_thrust, double min_throttle, double isp, double cd, double area)
    : dry_mass(dry_mass), fuel_mass(initial_fuel), max_thrust(max_thrust), min_throttle(min_throttle), isp(isp),
      current_throttle(0.0), thrust_direction(Vector3D(0, 1, 0)), drag_coefficient(cd), cross_sectional_area(area) {
    if (!(dry_mass >= 0.0 && initial_fuel >= 0.0 && max_thrust >= 0.0 &&
          isp > 0.0 && min_throttle >= 0.0 && min_throttle <= 1.0)) {
        throw std::invalid_argument(
            "Spacecraft requires mass, thrust, & Isp > 0, and min throttle in [0, 1]");
    }
}

void Spacecraft::shutdown_thruster() {
    //Conserve fuel if fuel mass is below 1 gram threshold by setting thrust to zero
    current_throttle = 0.0;
    thrust_direction = Vector3D(0.0, 0.0, 0.0);
}

//Call setters
void Spacecraft::set_state(const Vector3D& pos, const Vector3D& vel) {
    position = pos;
    velocity = vel;
    acceleration = Vector3D(0, 0, 0);
}

//Call flight commands
void Spacecraft::command_thruster(double throttle_request, const Vector3D& direction_request) {
    if (fuel_mass <= fuel_empty_kg) {
        fuel_mass = 0.0;
        shutdown_thruster();
        return;
    }

    if (throttle_request > 0.0) {
        current_throttle = std::clamp(throttle_request, min_throttle, 1.0);
    } else {
        current_throttle = 0.0;
    }

    thrust_direction = direction_request.normalize();
}

Vector3D Spacecraft::calculate_thrust_force() const {
    double force_magnitude = current_throttle * max_thrust;
    return thrust_direction * force_magnitude;
}

void Spacecraft::update_mass(double dt) {
    if (fuel_mass <= fuel_empty_kg) {
        fuel_mass = 0.0;
        shutdown_thruster();
        return;
    }

    // Mass flow rate equation: m_dot = Thrust / (Isp * g0)
    double thrust_force = current_throttle * max_thrust;
    double mass_flow_rate = thrust_force / (isp * G0); // kg/s

    fuel_mass -= mass_flow_rate * dt; // Subtract mass flow rate per timestep

    if (fuel_mass <= fuel_empty_kg) {
        fuel_mass = 0.0;
        shutdown_thruster();
        std::cout << "WARNING: Propellant exhaustion. Main engine cut-off (MECO) initiating." << std::endl;
    }
}

void Spacecraft::update_kinematics(const Vector3D& next_pos, const Vector3D& next_vel, const Vector3D& next_accel) {
    position = next_pos;
    velocity = next_vel;
    acceleration = next_accel;
}
