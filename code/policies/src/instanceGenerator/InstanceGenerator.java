package instanceGenerator;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileNotFoundException;
import java.io.FileReader;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.Random;
import java.util.SplittableRandom;

import dataStructures.DataHandler;
import parameters.GlobalParameters;
import dataStructures.CustomerNode;

/**
 * This class holds all the logic for generating a new instance/scenario of realizations of new requests
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class InstanceGenerator {

	/**
	 * Name of the txt file with the EDF instance:
	 */
	private String edf_instance_identifier;
	
	private String distribution_type;
	
	/**
	 * Degree of dynamism
	 */
	private double degree_dynamism;
	
	/**
	 * Arrival rate of new on-demand tasks:
	 */
	private double arrival_rate;
	
	/**
	 * Number of scenarios to consider for each partition of scheduled customers
	 */
	
	private int number_scenarios;
	
	/**
	 * Instance ID
	 */
	
	private int instance;
	
	/**
	 * This method creates a new instance generator.
	 * @param edf_instance_identifier
	 * @param degree_dynamism
	 * @param arrival_rate
	 */
	public InstanceGenerator(int instance,String edf_instance_identifier, double degree_dynamism, double arrival_rate, int number_scenarios) {
		
		this.setInstance(instance);
		this.edf_instance_identifier = edf_instance_identifier;
		String[] parts = this.edf_instance_identifier.split("_");
		distribution_type = parts[4].replace(".txt", "");
		this.setDegree_dynamism(degree_dynamism);
		this.arrival_rate = arrival_rate;
		this.setNumber_scenarios(number_scenarios);
		
	}
	
	
	
	/**
	 * This method simulates events given some events that already happened.
	 * This method is used by the rollout algorithm.
	 */
	public void generateInstance(DataHandler dataH, double elapsed_time,int current_scenario) {
		

		// Compute the number of on-demand tasks:
			
			int number_dynamic = dataH.number_ondemand;
		
		// Initialize lists to store the ids of the scheduled:
		
			ArrayList<Integer> scheduled_ids = new ArrayList<Integer>();
			ArrayList<Double> service_times = new ArrayList<Double>();
			ArrayList<Double> x_coors = new ArrayList<Double>();
			ArrayList<Double> y_coors = new ArrayList<Double>();
			ArrayList<Double> priorities_scheduled = new ArrayList<Double>();
			ArrayList<Integer> day_scheduled = new ArrayList<Integer>();
			ArrayList<Integer> cluster_scheduled = new ArrayList<Integer>();
			
			
		// Initialize the seed of the random numbers generator:
			
			// Random gives almost the same first number for consecutive small seeds, so the seed is mixed first:
			
			Random r = new Random(new SplittableRandom(current_scenario).nextLong());
			
		// Populate the scheduled tasks: (They do not change)
			
			for(CustomerNode node : dataH.scheduled_nodes) {
				  
				scheduled_ids.add(node.id);

				double service_time = node.service;
				service_times.add(service_time);
				
				double x_coor = node.coor_x;
				x_coors.add(x_coor);
				
				double y_coor = node.coor_y;
				y_coors.add(y_coor);
				
				priorities_scheduled.add(node.reward);
				
				day_scheduled.add(node.day);
				cluster_scheduled.add(node.cluster_id);
				
			}
			
		// Populate the on-demand tasks:
			
			// Initialize the list of on-demand customers ids and the arrival times:
			
			ArrayList<Integer> dynamic_ids = new ArrayList<Integer>();
			ArrayList<Double> arrival_times = new ArrayList<Double>();
			ArrayList<Double> priorities_dynamic = new ArrayList<Double>();
			ArrayList<Integer> day_dynamic = new ArrayList<Integer>();
			ArrayList<Integer> cluster_dynamic = new ArrayList<Integer>();
			
			double arrival_time = 0;
			
			// Add the on-demand tasks that already occurred (During the simulation).
			
			for(CustomerNode node : dataH.ondemand_nodes) {
				
				if(node.tw_a <= elapsed_time) {
					
					arrival_time = node.tw_a;
					arrival_times.add(arrival_time);
					dynamic_ids.add(dynamic_ids.size());
					
					double service_time = node.service;
					service_times.add(service_time);
					
					double x_coor = node.coor_x;
					x_coors.add(x_coor);
					
					double y_coor = node.coor_y;
					y_coors.add(y_coor);
					
					priorities_dynamic.add(node.reward);
					day_dynamic.add(node.day);
					cluster_dynamic.add(node.cluster_id);
					
				}
				
			}
			
			// Read the nodes and their information of vienna!
			
				int num_nodes = 0;
				ArrayList<Integer> ids = new ArrayList<Integer>();
				ArrayList<Double> longitudes = new ArrayList<Double>();
				ArrayList<Double> latitudes = new ArrayList<Double>();
				ArrayList<Integer> clusters = new ArrayList<Integer>();
				ArrayList<Integer> ids_cluster1 = new ArrayList<Integer>();
				ArrayList<Integer> ids_cluster2 = new ArrayList<Integer>();
				ArrayList<Integer> ids_cluster3 = new ArrayList<Integer>();
				
				try {
					BufferedReader buff = new BufferedReader(new FileReader("./instances/"+"data"+".txt"));
						
					
					String line = buff.readLine();
					line = buff.readLine();
					while(line != null) {
						String[] parts = line.split(";");
						ids.add(Integer.parseInt(parts[0]));
						longitudes.add(Double.parseDouble(parts[2]));
						latitudes.add(Double.parseDouble(parts[1]));
						int cluster = Integer.parseInt(parts[4]);
						clusters.add(cluster);
						if(cluster == 1) {
							ids_cluster1.add(Integer.parseInt(parts[0]));
						}
						if(cluster == 2) {
							ids_cluster2.add(Integer.parseInt(parts[0]));
						}
						if(cluster == 3) {
							ids_cluster3.add(Integer.parseInt(parts[0]));
						}
						num_nodes++;
						line = buff.readLine();
					}
					
				
					buff.close();
				}catch(Exception e) {
					System.out.println("Error reading the data file with all the customers");
					e.printStackTrace();
					System.exit(0);
					
				}

			

			// Populate the dynamic tasks, by sampling tasks of the nodes in the EDF instance.
				
				if(this.distribution_type.equals("UTI")) {
					
					while(needsMoreRequests(dynamic_ids.size(),number_dynamic,arrival_time)) {
						  
						arrival_time += getNext(r,this.arrival_rate);
						arrival_times.add(arrival_time);
						dynamic_ids.add(dynamic_ids.size());
					
						double service_time = r.nextDouble(20,35);
						service_times.add(Math.round(service_time * 100.0)/100.0);
						
						int original_id;
						
						// Pick one of the three zones with the same probability, and then a node in it:
						
						int zone = r.nextInt(0,3);
						ArrayList<Integer> ids_zone = zone == 0 ? ids_cluster1 : (zone == 1 ? ids_cluster2 : ids_cluster3);
						original_id = ids_zone.get(r.nextInt(0,ids_zone.size()));
						double x_coor = longitudes.get(original_id);
						x_coors.add(x_coor);
						
						double y_coor = latitudes.get(original_id);
						y_coors.add(y_coor);
						
						cluster_dynamic.add(clusters.get(original_id));
						
					}
					
				}
				
				if(this.distribution_type.equals("CTI")) {
					
					while(needsMoreRequests(dynamic_ids.size(),number_dynamic,arrival_time)) {
						  
						arrival_time += getNext(r,this.arrival_rate);
						arrival_times.add(arrival_time);
						dynamic_ids.add(dynamic_ids.size());
					
						double service_time = r.nextDouble(20,35);
						service_times.add(Math.round(service_time * 100.0)/100.0);
						
						// Pick a cluster:
						
						double probability = r.nextDouble();
						int cluster = 1;
						if(probability >= 0.5) {
							cluster = 2;
						}
						
						if(cluster == 1) {
							int original_id = ids_cluster1.get(r.nextInt(0,ids_cluster1.size()));
							double x_coor = longitudes.get(original_id);
							x_coors.add(x_coor);
							
							double y_coor = latitudes.get(original_id);
							y_coors.add(y_coor);
							cluster_dynamic.add(clusters.get(original_id));
							
						}else if(cluster == 2) {
							int original_id = ids_cluster2.get(r.nextInt(0,ids_cluster2.size()));
							double x_coor = longitudes.get(original_id);
							x_coors.add(x_coor);
							
							double y_coor = latitudes.get(original_id);
							y_coors.add(y_coor);
							cluster_dynamic.add(clusters.get(original_id));
							
						}
						
						
						
						
						
						
						
					}
					
				}
				
				if(this.distribution_type.equals("CTD")) {
					
					double probability_cluster1 = (-0.8 / GlobalParameters.ROUTE_DURATION_LIMIT) * arrival_time + 0.8;
					while(needsMoreRequests(dynamic_ids.size(),number_dynamic,arrival_time) && arrival_time <= GlobalParameters.ROUTE_DURATION_LIMIT) {
						  
						arrival_time += getNext(r,this.arrival_rate);
						arrival_times.add(arrival_time);
						dynamic_ids.add(dynamic_ids.size());
					
						double service_time = r.nextDouble(20,35);
						service_times.add(Math.round(service_time * 100.0)/100.0);
						
						// Pick a cluster:
						
						double probability = r.nextDouble();
						int cluster = 1;
						if(probability >= probability_cluster1) {
							cluster = 2;
						}
						
						// Depending on the cluster pick a node:
						
						if(cluster == 1) {
							int original_id = ids_cluster1.get(r.nextInt(0,ids_cluster1.size()));
							double x_coor = longitudes.get(original_id);
							x_coors.add(x_coor);
							
							double y_coor = latitudes.get(original_id);
							y_coors.add(y_coor);
							cluster_dynamic.add(clusters.get(original_id));
							
						}else if(cluster == 2) {
							int original_id = ids_cluster2.get(r.nextInt(0,ids_cluster2.size()));
							double x_coor = longitudes.get(original_id);
							x_coors.add(x_coor);
							
							double y_coor = latitudes.get(original_id);
							y_coors.add(y_coor);
							cluster_dynamic.add(clusters.get(original_id));
							
						}
						
						// Update the probability:
						
						probability_cluster1 = (-0.8 / GlobalParameters.ROUTE_DURATION_LIMIT) * arrival_time + 0.8;
						
	
					}
					
				}
				
				
			// Print the file:
				
				printInstanceFileLookahead(dataH,scheduled_ids,dynamic_ids,day_scheduled, day_dynamic, cluster_scheduled,cluster_dynamic,arrival_times,service_times,x_coors,y_coors,priorities_scheduled,priorities_dynamic,current_scenario);
				
			
				
	}
	
	
	/**
	 * Arrivals are sampled until the end of the horizon (later ones are not printed), as the number of requests is not known in advance.
	 */
	private boolean needsMoreRequests(int number_sampled, int number_instance, double arrival_time) {
		return arrival_time <= GlobalParameters.ROUTE_DURATION_LIMIT;
	}
	
	/**
	 * Obtains the time of the next event:
	 * @param r
	 * @param lambda
	 * @return
	 */
	public double getNext(Random r, double lambda) {
	    return  Math.log(1-r.nextDouble())/(-lambda);
	}
	
	
	
	/**
	 * Prints the file associated with the instance:
	 * @param scenario
	 * @param data
	 * @param scheduled
	 * @param dynamic
	 * @param arrivals
	 * @param service_times
	 * @param x_coors
	 * @param y_coors
	 */
	public void printInstanceFileLookahead(DataHandler data,ArrayList<Integer> scheduled, ArrayList<Integer> dynamic,ArrayList<Integer> days_scheduled,ArrayList<Integer> days_dynamic,ArrayList<Integer> cluster_scheduled,ArrayList<Integer> cluster_dynamic, ArrayList<Double> arrivals,ArrayList<Double> service_times,ArrayList<Double> x_coors,ArrayList<Double> y_coors,ArrayList<Double> priorities_scheduled,ArrayList<Double> priorities_dynamic, int current_scenario) {
		
		
		try {
			// Create a print writer:
			
				String inst_identf = this.edf_instance_identifier.replace(".txt", "");
				PrintWriter pw = new PrintWriter(new File("./auxiliar/"+inst_identf+"_scenario_"+current_scenario+".txt"));
				pw.println("id;longitude;latitude;day;service_time_min;cluster_id;type;reward;arrivaltime");
				
			// First scheduled customer is set as the depot:
				
				for(int i = 0; i < 1; i++) {
					
					pw.println((i+1)+";"+data.start_depot.coor_x+";"+data.start_depot.coor_y+";"+data.edf_instance_id+";"+0.00+";"+1+";"+"Depot"+";"+0.00);
					
				}
				
			// Print the scheduled customers:
				
				for(int i = 0; i <scheduled.size(); i++) {
					
					int current = scheduled.get(i);
					pw.println((i+2)+";"+x_coors.get(current-1)+";"+y_coors.get(current-1)+";"+data.edf_instance_id+";"+service_times.get(i)+";"+cluster_scheduled.get(i)+";"+"Scheduled"+";"+0.00);
					
				}
				
			// Print the on-demand customers:
				
				for(int i = 0; i <dynamic.size(); i++) {
					
					if(arrivals.get(i) < GlobalParameters.ROUTE_DURATION_LIMIT) {
						
						pw.println((i+2+scheduled.size())+";"+x_coors.get(i+scheduled.size())+";"+y_coors.get(i+scheduled.size())+";"+data.edf_instance_id+";"+service_times.get(i+scheduled.size())+";"+cluster_dynamic.get(i)+";"+"OnDemand"+";"+(Math.round(arrivals.get(i) * 100.0)/100.0));
						
					}
					
				}	
				
			// Close the print writer:
				
				pw.close();
				
		} catch (FileNotFoundException e) {
			System.out.println("Problem printing the instance file");
			e.printStackTrace();
		}
		
	}



	public int getInstance() {
		return instance;
	}



	public void setInstance(int instance) {
		this.instance = instance;
	}



	public int getNumber_scenarios() {
		return number_scenarios;
	}



	public void setNumber_scenarios(int number_scenarios) {
		this.number_scenarios = number_scenarios;
	}



	public double getDegree_dynamism() {
		return degree_dynamism;
	}



	public void setDegree_dynamism(double degree_dynamism) {
		this.degree_dynamism = degree_dynamism;
	}
}
