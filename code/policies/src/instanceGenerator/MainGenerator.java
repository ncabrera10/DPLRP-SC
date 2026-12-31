package instanceGenerator;

import dataStructures.DataHandler;

public class MainGenerator {
	
	/**
	 * This method will trigger the process that samples new events
	 * As a result a txt file will be printed in the "./Auxiliar" folder
	 * 
	 * @param data
	 * @param elapsed_time
	 */
	public MainGenerator(DataHandler data, double elapsed_time, int current_scenario) {
		
		
		// ----------------SELECT THE MAIN PARAMETERS-----------------------
		
				String identifier = data.getData_file();
				identifier = identifier.replace(".txt", "");
				String[] parts_instance = identifier.split("_");
					
				// Select the id for the instance we will create:
				
					int current_instance = Integer.parseInt(parts_instance[1]); 
					
				// Arrival rate of on-demand tasks (per minute):
					
					double arrival_rate = Double.parseDouble(parts_instance[3]);
					
				//  Degree of dynamism
					
					double dynamism_degree = Double.parseDouble(parts_instance[2]);
				
			// ------------------------------------------------------------------	

			// Store the instance name file:
				
					String instance_identifier = data.getData_file();
			
			// Runs the code:
			
				try {
					
					// Runs the instance generator procedure:
						
						InstanceGenerator instanceGenerator = new InstanceGenerator(current_instance,instance_identifier,dynamism_degree,arrival_rate,1);
						instanceGenerator.generateInstance(data, elapsed_time,current_scenario);		
	
					
				}catch(Exception e) {
					
					System.out.println("A problem sampling new events");
					e.printStackTrace();
					System.exit(0);
				} 
		
	}
}
