package dataStructures;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;

import parameters.GlobalParameters;
import util.GeographicCalculator;

public class DataHandler {

	// Instance information:
	
		/**
		 * Instance data file
		 */
		
		private static String data_file;
		
		/**
		 * Number of scheduled tasks
		 */
		
		public static int number_scheduled = 0;
		
		/**
		 * Number of on-demand tasks
		 */
		public static int number_ondemand = 0;
		
		/**
		 * Instance number of customers
		 */
		
		public static int number_customers;
		
		/**
		 * Instance number of nodes
		 */
		
		public static int number_nodes;
		
		/**
		 * Service times
		 */
		private static ArrayList<Double> service_times;
		
		/**
		 * Rewards
		 */
		private static ArrayList<Double> rewards;
		
		public static double total_reward; 
		
		/**
		 * Threads
		 */
		public static Thread[] threads;
		
		/**
		 * Array with all nodes
		 */
		public static Node[] nodes;
		
		/**
		 * ID of EDF instance used to generate the instance
		 */
		
		public int edf_instance_id;
		
		/**
		 * List of arcs
		 */
		public HashMap<String,Arc> arcs;
		
		
		
		public DataHandler(String instance_name) throws IOException {

			// Initialize main values:
			
				DataHandler.setData_file(instance_name);
				
			// Initialize the threads for the pulse algorithm:
				
				threads = new Thread[GlobalParameters.PULSE_NUM_THREADS+1];
				for (int i = 0; i < threads.length; i++) {
					threads[i] = new Thread();
				}
				
			// Creates the graph manager:
				
				new GraphManager();
				
			// Read the tasks information:
				
				readTasks();
				
			// Initializes the container for the distance/times matrices:
				
				new InstanceMatrices(400);
				
			// Initialize the graph manager:
				
				GraphManager.initializeGraphManager();
				
			// Create arcs:
				
				createArcs();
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
				service_times = new ArrayList<Double>();
				rewards = new ArrayList<Double>();
				
				String line = buff.readLine();
				int num_nodos = 0;
				line = buff.readLine();
				while(line != null) {
					String[] parts = line.split(";");
					int id = Integer.parseInt(parts[0]);
					String type = parts[6];
					double coor_x = Double.parseDouble(parts[1]); //Longitude
					double coor_y = Double.parseDouble(parts[2]); //Latitude
					double service = Double.parseDouble(parts[4]); // Service time
					double early = Double.parseDouble(parts[7]); // Start of the time window
					//double reward = 1; // Reward
					//double reward = 0;//Double.parseDouble(parts[7]);
					
					service_times.add(service);
					//rewards.add(reward);
					
					if (type.equals("Depot")) { // This means that we are reading the information of the depot:
						
						StartDepot node1 = new StartDepot(id-1,coor_x,coor_y,early,GlobalParameters.ROUTE_DURATION_LIMIT);
						
						GraphManager.start_depot = node1;
						rewards.add(0.0);
						if(GlobalParameters.BOUND_LOWER_TIME_PULSE_FRAC != -1) {

							GlobalParameters.BOUND_LOWER_TIME_PULSE = (int) (GlobalParameters.ROUTE_DURATION_LIMIT * GlobalParameters.BOUND_LOWER_TIME_PULSE_FRAC);

						}

					}else {
						
						if(type.equals("Scheduled")) {
							CustomerNode node = new CustomerNode(id-1,coor_x,coor_y,early,GlobalParameters.ROUTE_DURATION_LIMIT,service,type,0);//reward
							GraphManager.customer_nodes.add(node);
							num_nodos++;
							setNumber_scheduled(getNumber_scheduled() + 1);
							rewards.add(0.0);
						}else {
							CustomerNode node = new CustomerNode(id-1,coor_x,coor_y,early,GlobalParameters.ROUTE_DURATION_LIMIT,service,type,1); //reward
							GraphManager.customer_nodes.add(node);
							num_nodos++;
							number_ondemand++;
							rewards.add(1.0);
							total_reward+=1.0;
						}
						number_nodes++;
					}
					
					line = buff.readLine();
				}
				EndDepot node2 = new EndDepot(num_nodos+1,GraphManager.start_depot.original_id,GraphManager.start_depot.coor_x,GraphManager.start_depot.coor_y,GraphManager.start_depot.tw_a,GlobalParameters.ROUTE_DURATION_LIMIT);
				GraphManager.end_depot = node2;
				number_customers = GraphManager.customer_nodes.size();
				number_nodes++;
				
				nodes = new Node[number_nodes];
				nodes[0] = GraphManager.start_depot;
				for(CustomerNode node : GraphManager.customer_nodes) {
					nodes[node.id] = node;
				}
				nodes[number_nodes-1] = GraphManager.end_depot;
				
			// Close the buffered reader:
				
				buff.close();
		
		}
		
		
		/**
		 * Stores an arc. The constructor of an arc also adds it to the lists of its tail, which the pricing searches:
		 * a second copy is searched too, but its reduced cost is never updated.
		 */
		private void addArc(String key, Arc arc) {
			arcs.put(key, arc);
			GraphManager.arcs.put(key, arc);
		}
		
		/**
		 * This method creates all the arcs.
		 */
		public void createArcs() {
			
			// Initializes the hashmap in which we will store all the arcs:
			
			arcs = new HashMap<String,Arc>();
			GeographicCalculator euc = new GeographicCalculator();
			
		// Driving arcs:
			
			// Arcs from the source depot to every customer node:
			
				for(CustomerNode node:GraphManager.customer_nodes) {
					
					double distance = euc.calc(GraphManager.start_depot.coor_x,GraphManager.start_depot.coor_y,node.coor_x, node.coor_y);
					double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED) + GlobalParameters.PARKING_TIME_MIN;
					
					if(GraphManager.start_depot.tw_a + time <= node.tw_b) {
						
						addArc(GraphManager.start_depot.id+"-"+node.id, new Arc(GraphManager.start_depot,node,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
						

					}
					
				}
				
				// Arcs from every customer to the end depot:
				
				for(CustomerNode node:GraphManager.customer_nodes) {
					
					double distance = euc.calc(node.coor_x, node.coor_y,GraphManager.end_depot.coor_x,GraphManager.end_depot.coor_y);
					double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED);
					
					if(node.tw_a + time <= GraphManager.end_depot.tw_b) {
						
						addArc(node.id+"-"+GraphManager.end_depot.id, new Arc(node,GraphManager.end_depot,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
						
					}
					
				}
				
			// Arcs from customers to other customers:
				
				for(CustomerNode node:GraphManager.customer_nodes) {
					
					for(CustomerNode node2:GraphManager.customer_nodes) {
						
						if(node.id != node2.id) {
							
							double distance =euc.calc(node.coor_x, node.coor_y,node2.coor_x,node2.coor_y);
							double time = ((60 * distance) / GlobalParameters.DRIVING_SPEED) + GlobalParameters.PARKING_TIME_MIN;	
							
							
							if(node.tw_a + node.service + time <= node2.tw_b) {
							
								addArc(node.id+"-"+node2.id, new Arc(node,node2,distance,distance*GlobalParameters.VARIABLE_COST,time,1));
								
							}
							
						}
						
					}
				}
				
		// Walking arcs :
				
			// Arcs from customers to other customers:
				
				for(CustomerNode node:GraphManager.customer_nodes) {
					
					for(CustomerNode node2:GraphManager.customer_nodes) {
						
						if(node.id != node2.id) {
							
							double distance =euc.calc(node.coor_x, node.coor_y,node2.coor_x,node2.coor_y);
							double time = ((60 * distance) / GlobalParameters.WALKING_SPEED);
							
							if(distance <= GlobalParameters.MAX_WD_B2P && node.tw_a + node.service + time <= node2.tw_b) {
							
								addArc(node.id+"_"+node2.id, new Arc(node,node2,distance,0,time,2));
								
							}
						}
						
					}
				}
						
		}	
		
		
		
		
		
		
		public double calc(double cx1, double cy1, double cx2, double cy2){
			return Math.sqrt(Math.pow((cx1-cx2),2)+Math.pow((cy1-cy2),2));
		}


		public static String getData_file() {
			return data_file;
		}


		public static void setData_file(String data_file) {
			DataHandler.data_file = data_file;
		}
		
		public static void printGraphInformation() {
			
			System.out.println("----------------------");
			
			for(CustomerNode node:GraphManager.customer_nodes) {
				System.out.println(node);
			}
			System.out.println("----------------------");
			
			System.out.println("----------------------");
			System.out.println(GraphManager.start_depot);
			System.out.println(GraphManager.end_depot);
			
			System.out.println("----------------------");
			
			System.out.println("");
			
			System.out.println("----------------------");

			
			System.out.println("");
			System.out.println("Graph: ");
			System.out.println("Number of arcs:"+GraphManager.arcs.keySet().size());
			
			for(Arc arc:GraphManager.arcs.values()) {
				
				if(arc.getT_mode() == 2) {
					System.out.println(arc+" - "+arc.getTail().coor_x+" - "+arc.getTail().coor_y);
				}
				
			}
			
			System.out.println("----------------------");
			
		}


		/**
		 * @return the service_times
		 */
		public static ArrayList<Double> getService_times() {
			return service_times;
		}


		/**
		 * @param service_times the service_times to set
		 */
		public void setService_times(ArrayList<Double> service_times) {
			DataHandler.service_times = service_times;
		}


		public static int getNumber_scheduled() {
			return number_scheduled;
		}


		public static void setNumber_scheduled(int number_scheduled) {
			DataHandler.number_scheduled = number_scheduled;
		}
		
		
		
		
}
