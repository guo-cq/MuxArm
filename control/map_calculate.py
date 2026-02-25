"""
Servo-to-Cable Mapping Utility
Maps servo IDs and cable IDs to axial positions and coil indices.
Used for hardware motion planning and execution.
"""

# Mapping table: servo_id -> {cable_id -> {'pos': axial_position, 'coi': coil_index}}
MAPPING = {
    0x01: {
        4: {'pos': 0, 'coi': 2}, 8: {'pos': 1, 'coi': 0}, 2: {'pos': 2, 'coi': 1},
        5: {'pos': 3, 'coi': 2}, 9: {'pos': 4, 'coi': 0}, 3: {'pos': 5, 'coi': 1},
        6: {'pos': 6, 'coi': 2}, 7: {'pos': 7, 'coi': 0}, 1: {'pos': 8, 'coi': 1},
    },
    0x02: {
        4: {'pos': 6, 'coi': 2}, 8: {'pos': 7, 'coi': 0}, 2: {'pos': 8, 'coi': 1},
        5: {'pos': 0, 'coi': 2}, 9: {'pos': 1, 'coi': 0}, 3: {'pos': 2, 'coi': 1},
        6: {'pos': 3, 'coi': 2}, 7: {'pos': 4, 'coi': 0}, 1: {'pos': 5, 'coi': 1},
    },
    0x03: {
        4: {'pos': 3, 'coi': 2}, 8: {'pos': 4, 'coi': 0}, 2: {'pos': 5, 'coi': 1},
        5: {'pos': 6, 'coi': 2}, 9: {'pos': 7, 'coi': 0}, 3: {'pos': 8, 'coi': 1},
        6: {'pos': 0, 'coi': 2}, 7: {'pos': 1, 'coi': 0}, 1: {'pos': 2, 'coi': 1},
    },
}


def get_cable_mapping(servo_id: int, cable_id: int) -> dict:
    """
    Get axial position and coil index for a given servo and cable.
    
    Args:
        servo_id: Servo motor ID (0x01, 0x02, or 0x03)
        cable_id: Cable ID (1-9)
        
    Returns:
        Dictionary with 'pos' (axial position) and 'coi' (coil index)
        
    Raises:
        KeyError: If servo_id or cable_id is invalid
    """
    return MAPPING[servo_id][cable_id]


if __name__ == "__main__":
    # Example usage
    servo_id = 0x02
    cable_id = 2
    
    entry = get_cable_mapping(servo_id, cable_id)
    print(f"Servo: 0x{servo_id:02X}, Cable: {cable_id}")
    print(f"Axial position: {entry['pos'] + 1}, Coil index: {entry['coi']}")
