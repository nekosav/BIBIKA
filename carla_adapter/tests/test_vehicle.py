
import carla
import random


def print_properties(obj, indent="  "):
    for name in sorted(dir(obj)):
        if name.startswith("_"):
            continue

        try:
            value = getattr(obj, name)
            if callable(value):
                continue
            print(f"{indent}{name}: {value}")
        except (AttributeError, RuntimeError):
            continue


def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)

    world = client.get_world()
    blueprint_library = world.get_blueprint_library()
    blueprint = blueprint_library.find("vehicle.tesla.model3")

    spawn_points = world.get_map().get_spawn_points()
    random.shuffle(spawn_points)

    vehicle = None

    for spawn_point in spawn_points:
        vehicle = world.try_spawn_actor(blueprint, spawn_point)
        if vehicle is not None:
            break

    if vehicle is None:
        raise RuntimeError("Не удалось создать vehicle.tesla.model3")

    try:
        vehicle.set_autopilot(False)
        vehicle.apply_control(
            carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0)
        )

        physics = vehicle.get_physics_control()
        bbox = vehicle.bounding_box

        print("\n========== VEHICLE ==========")
        print(f"Model: {vehicle.type_id}")
        print(f"Actor ID: {vehicle.id}")
        print(f"CARLA version: {client.get_server_version()}")

        print("\n========== DIMENSIONS ==========")
        print(f"Length: {2 * bbox.extent.x:.3f} m")
        print(f"Width:  {2 * bbox.extent.y:.3f} m")
        print(f"Height: {2 * bbox.extent.z:.3f} m")

        print("\n========== PHYSICS ==========")
        print_properties(physics)

        print("\n========== STEERING CURVE ==========")
        for point in physics.steering_curve:
            print(f"Speed: {point.x:.2f}, Limit: {point.y:.4f}")

        print("\n========== TORQUE CURVE ==========")
        for point in physics.torque_curve:
            print(f"RPM: {point.x:.2f}, Torque: {point.y:.2f} Nm")

        print("\n========== WHEELS ==========")

        for i, wheel in enumerate(physics.wheels):
            print(f"\n--- Wheel {i} ---")
            print_properties(wheel, indent="    ")

        print("\n========== STEERING LIMITS ==========")
        for i, wheel in enumerate(physics.wheels):
            print(
                f"Wheel {i}: "
                f"max_steer_angle = {wheel.max_steer_angle:.2f} deg"
            )

        print("\nАвтомобиль создан. Нажмите Enter для удаления.")
        input()

    finally:
        vehicle.destroy()
        print("Автомобиль удалён.")


if __name__ == "__main__":
    main()
