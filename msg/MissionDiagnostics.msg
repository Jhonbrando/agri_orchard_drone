# Diagnostico y estado de la mision (se publica en /agri_state) - US-06
string flight_state         # IDLE | TAKEOFF | PATROLLING | AVOIDING_OBSTACLE | LOW_BATTERY_ALERT | COMPLETED
float32 mission_progress    # 0 a 100 (%), trees_inspected / total_trees
uint32 trees_inspected      # arboles inspeccionados (mensajes en /agri_orchard/tree_report)
uint32 total_trees          # arboles de la mision
float32 battery_percentage  # 0 a 100 (%), bateria simulada
bool low_battery_alert      # true si battery_percentage < 15.0
string status_message       # resumen legible del estado
