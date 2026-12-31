 package dataStructures;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;

import parameters.GlobalParameters;
import util.GeographicCalculator;

/**
 * This class contains the main data from a given instance.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class DataHandler {

	// Instance information:
	
		/**
		 * Instance data file
		 */
		
		private String data_file;
		
		/**
		 * In which way are the on-demand customers distributed:
		 */
		private String distribution_type;
		
		/**
		 * List containing all the scheduled tasks:
		 */
		public ArrayList<CustomerNode> scheduled_nodes;
		
		/**
		 * List containing all the on demand tasks:
		 */
		public ArrayList<CustomerNode> ondemand_nodes;
		
		/**
		 * List containing all the on tasks:
		 */
		public ArrayList<CustomerNode> customer_nodes;
		
		/**
		 * Array with all nodes
		 */
		public Node[] nodes;
		
		/**
		 * List of arcs
		 */
		public HashMap<String,Arc> arcs;
		
		/**
		 * List of events
		 */
		
		public ArrayList<Event> events;
		
		/**
		 * A reference to the depot
		 */
		public StartDepot start_depot;
		
		/**
		 * Service times for each task
		 */
		private ArrayList<Double> service_times;
		
		/**
		 * Number of scheduled tasks
		 */
		
		public int number_scheduled = 0;
		
		/**
		 * Number of on-demand tasks
		 */
		
		public int number_ondemand = 0;
		
		/**
		 * Instance number of nodes
		 */
		
		public int number_nodes = 0;

		/**
		 * Holds an object to keep track of the key performance metrics
		 */
		
		public StatsKeeper stats;
		
		/**
		 * ID of EDF instance used to generate the instance
		 */
		
		public int edf_instance_id;
		
		/**
		 * Number of walking arcs
		 */
		public int number_walking_arcs;
		
		/**
		 * Number of driving arcs
		 */
		public int number_driving_arcs;
		
		/**
		 * This method creates a new data handler
		 * @param instance_name
		 * @throws IOException
		 */
		public DataHandler(String instance_name) throws IOException {

			// Initialize main values:
			
				setData_file(instance_name);
			
			// Initializes the container for key statistics:
				
				stats = new StatsKeeper();
				
			// Read the tasks information:
				
				readTasks();
				
			// Initializes the container for the distance/times matrices:
				
				new InstanceMatrices(400);
				
			// Create arcs:
				
				createArcs();
				
		}
		
		/**
		 * This method creates a new data handler for the rollout procedure.
		 * @param instance_name
		 * @param scenario 
		 * @throws IOException
		 */
		public DataHandler(String instance_name, int scenario) throws IOException {
			
			// Initialize main values:
			
				setData_file(instance_name);
			
			// Initializes the cointaner for key statistics:
				
				stats = new StatsKeeper();
				
			// Read the tasks information:
				
				readTasks_rollout(scenario);
				
			// Create arcs:
				
				createArcs_rollout();
		}
		
		
		/**
		 * This method reads the information of the tasks
		 * @throws IOException 
		 */
		public void readTasks() throws IOException {
			
			// Create the path to the instance file:
			
				String path_to_file = GlobalParameters.INSTANCE_FOLDER+getData_file();

			// Create a buffered reader:
				
				BufferedReader buff = new BufferedReader(new FileReader(path_to_file));
	
			// Read the nodes information:
				
				// Initialize the arrays to store the service times, the customer nodes, the scheduled nodes, and the on demand nodes:
				
				service_times = new ArrayList<Double>();
				customer_nodes = new ArrayList<CustomerNode>();
				scheduled_nodes = new ArrayList<CustomerNode>();
				ondemand_nodes = new ArrayList<CustomerNode>();
				
				// Initialize the array to store the events:
				
				events = new ArrayList<Event>();
				
				// Add the first event:
				
				events.add(new Event("Start",-1,null));
				
				// Read the txt file line by line:
				
					// Read the first line:
				
						String line = buff.readLine();
						line = buff.readLine(); //Skip the first line

					// Read the remaining lines:
						
						while(line != null && !line.isEmpty()) {
							
							// Recover the information of the current node:
							
								String[] parts = line.split(";");
								int id = Integer.parseInt(parts[0]);
								String type = parts[6];
								int day = Integer.parseInt(parts[3]); //Day
								int cluster_id = Integer.parseInt(parts[5]);
								double coor_x = Double.parseDouble(parts[1]); //Longitude
								double coor_y = Double.parseDouble(parts[2]); //Latitude
								double service = Double.parseDouble(parts[4]); // Service time
								double early = Double.parseDouble(parts[7]); // Start of the time window
								double reward = 1; // Reward
								
							// Store the service time:
							
								service_times.add(service); 
							
							// If the depot:
								
							if (type.equals("Depot")) { // This means that we are reading the information of the depot:
								
								StartDepot node1 = new StartDepot(id-1,coor_x,coor_y,early,GlobalParameters.ROUTE_DURATION_LIMIT,day,cluster_id);
								start_depot = node1;
								number_nodes++;
								
							}else { //If a customer node:
								
								CustomerNode node = new CustomerNode(id-1,coor_x,coor_y,early,GlobalParameters.ROUTE_DURATION_LIMIT,service,type,reward,day,cluster_id);
								customer_nodes.add(node);
								number_nodes++;
								if(type.equals("Scheduled")) { //If scheduled
									number_scheduled++;
									scheduled_nodes.add(node);
								}else { // If on-demand
									number_ondemand++;
									ondemand_nodes.add(node);
									events.add(new Event("OnDemandArrival",early,node));
									
								}
							}
							
							line = buff.readLine();
						}

				// Create an array for easy access to every node:
						
						nodes = new Node[number_nodes];
						
				// Store the start depot:
						
					nodes[0] = start_depot;
					
				// Store the customer nodes:
					
					for(CustomerNode node : customer_nodes) {
						nodes[node.id] = node;
					}
				
				// Store the last event:
					
					events.add(new Event("End",GlobalParameters.ROUTE_DURATION_LIMIT,null));
				
			// Close the buffered reader:
				
				buff.close();
		
		}
		
		/**
		 * This method reads the information of the tasks
		 * @throws IOException 
		 */
		public void readTasks_rollout(int current_scenario) throws IOException {
			
			// Create the path to the instance file:
				String inst_identf = this.data_file.replace(".txt", "");
				String path_to_file = "./auxiliar/"+inst_identf+"_scenario_"+current_scenario+".txt";

			// Create a buffered reader:
				
				BufferedReader buff = new BufferedReader(new FileReader(path_to_file));
	
			// Read the nodes information:
				
				// Initialize the arrays to store the service times, the customer nodes, the scheduled nodes, and the on demand nodes:
				
					service_times = new ArrayList<Double>();
					customer_nodes = new ArrayList<CustomerNode>();
					scheduled_nodes = new ArrayList<CustomerNode>();
					ondemand_nodes = new ArrayList<CustomerNode>();
					events = new ArrayList<Event>();
				
				// Add the first event:
						
				events.add(new Event("Start",-1,null));
				
				// Read line by line:
				
					String line = buff.readLine();
					line = buff.readLine(); //Skip the first line
	
					while(line != null) {
						String[] parts = line.split(";"); //id;longitude;latitude;day;service_time_min;cluster_id;type;arrival_time;reward
						int id = Integer.parseInt(parts[0]);
						String type = parts[6];
						int day = Integer.parseInt(parts[3]); //Day
						int cluster_id = Integer.parseInt(parts[5]);
						double coor_x = Double.parseDouble(parts[1]); //Longitude
						double coor_y = Double.parseDouble(parts[2]); //Latitude
						double service = Double.parseDouble(parts[4]); // Service time
						double early = Double.parseDouble(parts[7]); // Start of the time window
						double reward = 1; // Reward
						
						service_times.add(service);
						
						if (type.equals("Depot")) { // This means that we are reading the information of the depot:
							
							StartDepot node1 = new StartDepot(id-1,coor_x,coor_y,early,GlobalParameters.ROUTE_DURATION_LIMIT,day,cluster_id);
							start_depot = node1;
							number_nodes++;
							
						}else {
							CustomerNode node = new CustomerNode(id-1,coor_x,coor_y,early,GlobalParameters.ROUTE_DURATION_LIMIT,service,type,reward,day,cluster_id);
							customer_nodes.add(node);
							number_nodes++;
							if(type.equals("Scheduled")) {
								number_scheduled++;
								scheduled_nodes.add(node);
							}else {
								number_ondemand++;
								ondemand_nodes.add(node);
								events.add(new Event("OnDemandArrival",early,node));
								
							}
						}
						
						line = buff.readLine();
					}

				// Store the nodes for easy acces:
					
					nodes = new Node[number_nodes];
					nodes[0] = start_depot;
					for(CustomerNode node : customer_nodes) {
						nodes[node.id] = node;
					}
					
				// Store the last event:
					
					events.add(new Event("End",GlobalParameters.ROUTE_DURATION_LIMIT,null));
				
			// Close the buffered reader:
				
				buff.close();
		
		}
		
		
		/**
		 * This method creates all the arcs.
		 * @throws IOException 
		 */
		public void createArcs() throws IOException {
				
			// Initializes the hashmap in which we will store all the arcs:
			
				arcs = new HashMap<String,Arc>();
				GeographicCalculator euc = new GeographicCalculator();
				
			// Driving arcs:
				
				// Arcs from the source depot to every customer node:
				
					for(CustomerNode node:customer_nodes) {
						
						double distance = euc.calc(start_depot.coor_x,start_depot.coor_y,node.coor_x, node.coor_y);
						double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED) + GlobalParameters.PARKING_TIME_MIN;
						
						if(start_depot.tw_a + time <= node.tw_b) {
							
							arcs.put(start_depot.id+"-"+node.id, new Arc(start_depot,node,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
							this.number_driving_arcs++;
						}
						
					}
					
					// Arcs from every customer to the source depot:
					
					for(CustomerNode node:customer_nodes) {
						
						double distance = euc.calc(node.coor_x, node.coor_y,start_depot.coor_x,start_depot.coor_y);
						double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED);
						
						if(node.tw_a + time <= start_depot.tw_b) {
							
							arcs.put(node.id+"-"+start_depot.id, new Arc(node,start_depot,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
							this.number_driving_arcs++;
						}
						
					}
					
				// Arcs from customers to other customers:
					
					for(CustomerNode node:customer_nodes) {
						
						for(CustomerNode node2:customer_nodes) {
							
							if(node.id != node2.id) {
								
								double distance =euc.calc(node.coor_x, node.coor_y,node2.coor_x,node2.coor_y);
								double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED) + GlobalParameters.PARKING_TIME_MIN;	
								
								
								if(node.tw_a + node.service + time <= node2.tw_b) {
								
									arcs.put(node.id+"-"+node2.id, new Arc(node,node2,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
									this.number_driving_arcs++;
								}
								
							}
							
						}
					}
					
			// Walking arcs :
					
				// Arcs from customers to other customers:
					
					for(CustomerNode node:customer_nodes) {
						
						for(CustomerNode node2:customer_nodes) {
							
							if(node.id != node2.id) {
								
								double distance =euc.calc(node.coor_x, node.coor_y,node2.coor_x,node2.coor_y);
								double time = ((60 * distance) / GlobalParameters.WALKING_SPEED);
								
								if(distance <= GlobalParameters.MAX_WD_B2P && node.tw_a + node.service + time <= node2.tw_b) {
								
									arcs.put(node.id+"_"+node2.id, new Arc(node,node2,distance,0,time,2));
									this.number_walking_arcs++;
								}
							}
							
						}
					}
						
		}	
		
		/**
		 * This method creates all the arcs for the rollout procedure:
		 * @throws IOException 
		 */
		public void createArcs_rollout() throws IOException {
				
			// Initializes the hashmap in which we will store all the arcs:
			
			arcs = new HashMap<String,Arc>();
			GeographicCalculator euc = new GeographicCalculator();
			
		// Driving arcs:
			
			// Arcs from the source depot to every customer node:
			
				for(CustomerNode node:customer_nodes) {
					
					double distance = euc.calc(start_depot.coor_x,start_depot.coor_y,node.coor_x, node.coor_y);
					double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED) + GlobalParameters.PARKING_TIME_MIN;
					
					if(start_depot.tw_a + time <= node.tw_b) {
						
						arcs.put(start_depot.id+"-"+node.id, new Arc(start_depot,node,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
						this.number_driving_arcs++;
					}
					
				}
				
				// Arcs from every customer to the source depot:
				
				for(CustomerNode node:customer_nodes) {
					
					double distance = euc.calc(node.coor_x, node.coor_y,start_depot.coor_x,start_depot.coor_y);
					double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED);
					
					if(node.tw_a + time <= start_depot.tw_b) {
						
						arcs.put(node.id+"-"+start_depot.id, new Arc(node,start_depot,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
						this.number_driving_arcs++;
					}
					
				}
				
			// Arcs from customers to other customers:
				
				for(CustomerNode node:customer_nodes) {
					
					for(CustomerNode node2:customer_nodes) {
						
						if(node.id != node2.id) {
							
							double distance =euc.calc(node.coor_x, node.coor_y,node2.coor_x,node2.coor_y);
							double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED) + GlobalParameters.PARKING_TIME_MIN;	
							
							
							if(node.tw_a + node.service + time <= node2.tw_b) {
							
								arcs.put(node.id+"-"+node2.id, new Arc(node,node2,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
								this.number_driving_arcs++;
							}
							
						}
						
					}
				}
				
		// Walking arcs :
				
			// Arcs from customers to other customers:
				
				for(CustomerNode node:customer_nodes) {
					
					for(CustomerNode node2:customer_nodes) {
						
						if(node.id != node2.id) {
							
							double distance =euc.calc(node.coor_x, node.coor_y,node2.coor_x,node2.coor_y);
							double time = ((60 * distance) / GlobalParameters.WALKING_SPEED);
							
							if(distance <= GlobalParameters.MAX_WD_B2P && node.tw_a + node.service + time <= node2.tw_b) {
							
								arcs.put(node.id+"_"+node2.id, new Arc(node,node2,distance,0,time,2));
								this.number_walking_arcs++;
							}
						}
						
					}
				}
						
		}	
		
		
	// Getters and setters:
	

		public String getData_file() {
			return data_file;
		}

		public void setData_file(String data_f) {
			data_file = data_f;
			String[] parts = data_file.split("_");
			distribution_type = parts[4].replace(".txt", "");
		}

		
		
		/**
		 * @return the distribution_type
		 */
		public String getDistribution_type() {
			return distribution_type;
		}

		/**
		 * @param distribution_type the distribution_type to set
		 */
		public void setDistribution_type(String distribution_type) {
			this.distribution_type = distribution_type;
		}

		/**
		 * @return the service_times
		 */
		public ArrayList<Double> getService_times() {
			return service_times;
		}


		/**
		 * @param service_times the service_times to set
		 * @return 
		 */
		public void setService_times(ArrayList<Double> service_t) {
			service_times = service_t;
		}


		
		
}
