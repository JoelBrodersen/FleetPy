import pandas as pd
import pathlib
import subprocess
import multiprocessing
import os
import re
import gzip
import shutil
import os
import math
import csv
import argparse
import xml.etree.ElementTree as ET
from tqdm import tqdm

py_path = pathlib.Path(__file__)

def get_current_max_key(FP_path):
    filenames = os.listdir(FP_path/"studies"/STUDY_NAME/"scenarios")
    keys = [filename.split("_")[0] for filename in filenames]
    pattern = r'^\d+$' ## only digits
    filtered_keys = [int(key) for key in keys if re.match(pattern, key)]
    return max(filtered_keys)

def list_str_to_list(list_str):
    items = list_str.split('-')
    return list(range(int(items[0]), int(items[-1]) + 1)) if len(items) > 1 else [int(items[0])]
    

class SimulationRunner:

    def __init__(self,selected_scenarios,study_name,sim_network_name,process_count,sumo_api="traci"):
        self.selected_scenarios = selected_scenarios
        self.sim_network_name = sim_network_name
        self.study_name = study_name
        self.process_count = process_count
        self.sumo_api = sumo_api
        self.py_path = pathlib.Path(__file__).resolve()
        sc_config = pd.read_csv(self.py_path.parent/"studies"/self.study_name/"simulation_parameters.csv")
        sc_config = sc_config.set_index('simulation_index')
        self.sc_config = sc_config
        self.sc_config_file_dict = {}
        self.res_dir = py_path.parent / "studies" / self.study_name / "results"

        self.rb_sc_config_path = self.py_path.parent.parent / "fleetpy_coupling" / "Routing_Behavior" / f"routing_behavior_config.csv"
        rb_sc_df = pd.read_csv(self.rb_sc_config_path)
        self.rb_sc_df = rb_sc_df.set_index("routing_behavior_scenario")

    def create_sc_config_files(self):
        
        if "Seeds" in self.sc_config.columns:
            new_rows = []
            for sc_index, row in tqdm(self.sc_config.iterrows(), total=self.sc_config.shape[0], desc="Adding Mutiple Seeds to Scenarios"):
                row_seed_list = list_str_to_list(row["Seeds"])

                for seed in row_seed_list:
                    new_row = row.copy()
                    new_row["simulation_index"] = int(sc_index)+1000*int(seed)               
                    new_row["random_seed"] = seed
                    new_rows.append(new_row)
            
            new_rows_df = pd.DataFrame(new_rows)

            self.sc_config = new_rows_df.set_index('simulation_index')

        
        for sc_index, row in tqdm(self.sc_config.iterrows(), total=self.sc_config.shape[0], desc="Creating Scenario Config Files"):
            if sc_index not in self.selected_scenarios:
                continue
            sc_df = pd.DataFrame()
            scenario_name = f'{str(sc_index).zfill(3)}_{row["network_name"]}_{row["MOD_demand_subset"]}_{row["sim_env"]}'
            p_cstr_dt = row.get('p_cstr_dt') if row.get('p_cstr_dt') is not None else 0
            p_cstr_wt = row.get('p_cstr_wt') if row.get('p_cstr_wt') is not None else 0
           
            sc_df["scenario_name"] = [scenario_name]
            sc_df["op_module"] = [str(row["op_module"])]
            if "rq_file" not in row.keys() or pd.isna(row['rq_file']):
                sc_df['rq_file'] = [f"{row['demand_base']}_s_{str(row['random_seed']).zfill(2)}_{row['MOD_demand_subset']}.csv"]
            else:
                sc_df['rq_file'] = [row['rq_file']]
            if "demand_name" not in row.keys() or pd.isna(row['demand_name']):
                sc_df['demand_name'] = [f"{row['demand_base']}_s_{str(row['random_seed']).zfill(2)}_{row['MOD_demand_subset']}"]
            else:
                sc_df['demand_name'] = [row['demand_name']]
            sc_df['op_fleet_composition'] = [f"{row['vehtype']}:{row['fleet_size']}"]
            sc_df["sim_declined_rq"] = [str(row["sim_declined_rq"])]
            sc_df['network_type'] = [row['network_type']]
            sc_df['op_vr_control_func_dict'] = [f"func_key:{row['objective_function']};vot:{row.get('vot')};vor:{row.get('vor')};p_cstr_dt:{p_cstr_dt};p_cstr_wt:{p_cstr_wt}"]
            sc_df['sim_env'] = [row['sim_env']]
            sc_df['network_name'] = [row['network_name']]
            sc_df['start_time'] = [int(row['start_time'])]  
            sc_df['end_time'] = [row['end_time']]
            sc_df['evaluation_int_start'] = [int(row['evaluation_int_start'])]
            sc_df['evaluation_int_end'] = [int(row['evaluation_int_end'])]
            sc_df['MOD_demand_subset'] = [row['MOD_demand_subset']]
            sc_df['sumo_t_update'] = [int(row['sumo_t_update']) if not pd.isna(row['sumo_t_update']) else 24 * 3600]
            sc_df['sumo_fcd_vehicles'] = [row['sumo_fcd_vehicles']]
            sc_df['random_seed'] = [int(row['random_seed'])]
            sc_df['Seeds'] = [row["Seeds"]]
            sc_df["rerouting_sc"] = [row["rerouting_sc"]]
            sc_df["hybrid_router"] = [int(row["hybrid_router"])]
            sc_df["p_ref"] = [float(row["p_ref"])]
            sc_df["reliable_tt_det"] = [int(row["reliable_tt_det"])]
            sc_df["f_det"] = [float(row["f_det"])]
            sc_df["reliable_tt_prob"] = [str(row["reliable_tt_prob"] if not pd.isna(row['reliable_tt_prob']) else None)]
            sc_df["k_quantile"] = [float(row["k_quantile"])]
            sc_df["rtt_corr_add"] = [float(row["rtt_corr_add"])]
            sc_df["op_max_wait_time"] = [float(row["op_max_wait_time"])]
            sc_df["routing_behavior_scenario"] = [int(row["routing_behavior_scenario"]) if not pd.isna(row['routing_behavior_scenario']) else None]
            if sc_df["routing_behavior_scenario"].values[0] is not None and not pd.isna(sc_df["routing_behavior_scenario"].values[0]):
                rb_key = sc_df["routing_behavior_scenario"].values[0]
                # ensure key type matches index (int or str)
                # get the 'config' value for the routing behavior scenario
                if rb_key in self.rb_sc_df.index:
                    config_value = self.rb_sc_df.at[rb_key, "config"]
                else:
                    raise ValueError(f"Routing behavior scenario {rb_key} not found in {self.rb_sc_config_path}.")
                sc_df["routing_behavior_config"] = [config_value]
            else:
                sc_df["routing_behavior_config"] = [None]
                
            if sc_df["routing_behavior_scenario"].values[0] is not None and not pd.isna(sc_df["routing_behavior_scenario"].values[0]):
                sc_df["demand_name"] = [f"{row['demand_base']}_s_{str(row['random_seed']).zfill(2)}_{row['MOD_demand_subset']}_rbsc_{str(int(row['routing_behavior_scenario'])).zfill(2)}"]
                sc_df["rq_file"] = [f"{row['demand_base']}_s_{str(row['random_seed']).zfill(2)}_{row['MOD_demand_subset']}_rbsc_{str(int(row['routing_behavior_scenario'])).zfill(2)}.csv"]
                sc_df["rq_type"] = ["IndividualRoutingBehaviorRequest"]
            sc_df["op_const_boarding_time"] = [float(row["op_const_boarding_time"])]
  
            self.sc_config_file_dict.update({sc_index:sc_df.squeeze()})
            sc_df.to_csv(py_path.parent/"studies"/self.study_name/"scenarios"/f"{scenario_name}.csv", index=False)

    def create_rerouting_xml_files(self):
        rerouting_cfg_path = self.py_path.parent.parent / "fleetpy_coupling" / "Simulation" / self.sim_network_name / "Rerouting" / "rerouting_scenarios.csv"
        with open(rerouting_cfg_path, 'r') as file:
            reader = csv.DictReader(file)
            for row in reader:
                closed_lanes = row['closed_lane'].split('*') if row['closed_lane'] else []
                root = ET.Element("additional")
                tree = ET.ElementTree(root)
                if row["type"] == "lane":
                    rerouter = ET.SubElement(root, 'rerouter', {'id': str(row['id']), 'edges': str(row['rerouter_edges']),"probability":str(row['probability'])})
                    param = ET.SubElement(rerouter, 'param', {'key': 'rerouting_name', 'value': str(row['rerouting_name'])})
                    interval = ET.SubElement(rerouter, 'interval', {'begin': row['begin_time'], 'end': row['end_time']})
                    for closed_lane in closed_lanes:
                        ET.SubElement(interval, 'closingLaneReroute', {'id': closed_lane, 'disallow': "all"})
                    self.indent_xml(root)
                    tree.write(rerouting_cfg_path.parent/f"{row['id']}_rerouting.add.xml", encoding='utf-8', xml_declaration=True)


    def run_fleetpy_sc(self,sc_index):
        MOD_demand_subset = self.sc_config_file_dict[sc_index].get("MOD_demand_subset")
        if MOD_demand_subset == None or pd.isna(MOD_demand_subset):
            sumocfg_path = self.py_path.parent.parent/"fleetpy_coupling"/"Simulation"/self.sim_network_name/"SUMO_Config"/f"{self.sim_network_name}_s_{str(self.sc_config_file_dict[sc_index]['random_seed']).zfill(2)}.sumocfg"
        else:
            if MOD_demand_subset == 1.0:
                demand_subset_str = "1"
            else:
                demand_subset_str = str(round(float(MOD_demand_subset),2))
        if self.sc_config_file_dict[sc_index].get("rerouting_sc") == None or math.isnan(self.sc_config_file_dict[sc_index].get("rerouting_sc")):

            sumocfg_path = self.py_path.parent.parent/"fleetpy_coupling"/"Simulation"/self.sim_network_name/"SUMO_Config"/f"{self.sim_network_name}_s_{str(self.sc_config_file_dict[sc_index]['random_seed']).zfill(2)}_{demand_subset_str}.sumocfg"
        
        
        else:
            rerouting_sc = self.sc_config_file_dict[sc_index].get("rerouting_sc")

            rerouting_sc = str(int(rerouting_sc))
            #rerouting_sc = str(int(self.sc_config_file_dict[sc_index].get("rerouting_sc").round()))
            sumocfg_path = self.py_path.parent.parent/"fleetpy_coupling"/"Simulation"/self.sim_network_name/"SUMO_Config"/f"{self.sim_network_name}_s_{str(self.sc_config_file_dict[sc_index]['random_seed']).zfill(2)}_{demand_subset_str}_r_{rerouting_sc.zfill(3)}.sumocfg"

        
        command = [
            "python",
            str(self.py_path.parent/"SUMOFleetPyServer.py"),
            str(self.py_path.parent/"studies"/self.study_name/"scenarios"/"constant_config.csv"),
            str(self.py_path.parent/"studies"/self.study_name/"scenarios"/f"{self.sc_config_file_dict[sc_index]['scenario_name']}.csv"),
            str(sumocfg_path),
            "sumo",
            "info",
            self.sumo_api
        ]
       # try:
        result = subprocess.run(command)

    def run_in_parallel(self):
        print(f"Running {sim_runner.selected_scenarios} on {sim_runner.process_count} processes in paralell.")
        # Create a pool of workers and execute the function in parallel
        with multiprocessing.Pool(self.process_count) as pool:
            pool.map(self.run_fleetpy_sc,self.selected_scenarios)  # Mapping the function to run across multiple processes


    def zip_files(self):
        zip_files = []
        for scenario in self.selected_scenarios:
            sc_res_dir = self.res_dir /self.sc_config_file_dict[scenario].get("scenario_name")
            zip_files.append(sc_res_dir / "00_simulation.log")
        
        for file_path in zip_files:
            if os.path.isfile(file_path):
                # Create the .gz file name
                gz_file_path = str(file_path) + '.gz'
                
                # Open the original file and the gzip file
                with open(file_path, 'rb') as f_in, gzip.open(gz_file_path, 'wb') as f_out:
                    # Copy the contents to the gzip file
                    shutil.copyfileobj(f_in, f_out)
                
                # Delete the original file
                os.remove(file_path)
                print(f"Compressed and deleted: {file_path}")
            else:
                print(f"File not found: {file_path}")
    
    def indent_xml(self, elem, level=0):
        i = "\n" + level * "  "
        if len(elem):
            if not elem.text or not elem.text.strip():
                elem.text = i + "  "
            if not elem.tail or not elem.tail.strip():
                elem.tail = i
            for elem in elem:
                self.indent_xml(elem, level + 1)
            if not elem.tail or not elem.tail.strip():
                elem.tail = i
        else:
            if level and (not elem.tail or not elem.tail.strip()):
                elem.tail = i

if __name__ == "__main__":
    # Get Arguments
    parser = argparse.ArgumentParser(description='Run FleetPy-SUMO Coupling.')
    parser.add_argument("--scenarios", "--sc", type=lambda s: [int(item) for item in s.split(',')], help="List of scenario IDs", default=None)
    parser.add_argument('--study_name',"--s", type=str, default=None, help='Study name')
    parser.add_argument('--processes',"--p", type=int, default=None, help='Number of Processes')
    parser.add_argument('--sim_network_name',"--n", type=str, default=None, help='Simulation Network Name')
    parser.add_argument('--sc_from', type=int, default=None, help='From Scenario...')
    parser.add_argument('--sc_to', type=int, default=None, help='To Scenario... (including)')
    parser.add_argument('--fp_path ', type=str, default=str(py_path.parent), help='Path to FleetPy repository')
    parser.add_argument('--fp_coupling_path ', type=str, default=str(py_path.parent.parent / "fleetpy_coupling"), help='Path to FleetPy Coupling repository')
    parser.add_argument('--sumo_api',"--a", type=str, default="traci", help='Which SUMO API to use (traci or libsumo)')
    args = parser.parse_args()
    print(f"Arguments: {args}")
    selected_scenarios =list(range(args.sc_from,args.sc_to+1)) if args.sc_from is not None and args.sc_to is not None else args.scenarios
    sim_runner = SimulationRunner(selected_scenarios=selected_scenarios,study_name=args.study_name,process_count=args.processes,sim_network_name=args.sim_network_name,sumo_api=args.sumo_api)
    sim_runner.create_sc_config_files()
    sim_runner.create_rerouting_xml_files()
    sim_runner.run_in_parallel()
    sim_runner.zip_files()
