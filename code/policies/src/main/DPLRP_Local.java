package main;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;

import director.Solver;
import parameters.GlobalParameters;
import parameters.GlobalParametersReader;

public class DPLRP_Local {

	public static void main(String[] args) {
		
		// ----------------SELECT THE MAIN PARAMETERS-----------------------
		
				// Select the txt file, with the instance specifications: The txt files are located in the experiments folder.
				
					String fileName = args[0]; 
					
				// Select the instance you want to run, (i.e., the line of the txt file): 1-4
				
					int current_instance = Integer.parseInt(args[1]); 
					
				// Configuration file name:
					
					String config_file = args[2];
				
				// Seed:
					
					int seed = Integer.parseInt(args[3]);
					
			// ------------------------------------------------------------------	
				
			// Main logic:
				
				
				// Create a buffered reader:
				
				try {
					BufferedReader reader = new BufferedReader(new FileReader("./experiments/"+fileName));
					int count = 0;
					String line = reader.readLine();
					count++;
					while(line != null && count < current_instance) {
						line = reader.readLine();
						count++;
					}
					
					args = line.split(";");
					reader.close();
					
				} catch (IOException e1) {
					System.out.println("The file does not exists");
					System.exit(0);
				}
				
			// Store the instance name file:
				
			String instance_identifier = args[1];
			int number_workers = Integer.parseInt(args[2]);
			
			// Runs the code:
			
				try {
					
					// Loads the global parameters: some paths, the precision..
					
						GlobalParametersReader.initialize("./config/"+config_file);
						GlobalParameters.NUMBER_WORKERS = number_workers;
						GlobalParameters.SEED = seed;
						
					// Check if the folder of the policy exists (For printing the results). If not, it creates it.
						
						String directoryName = GlobalParameters.RESULT_FOLDER;
						File directory = new File(directoryName);
					    if (! directory.exists()){
					        directory.mkdir();
					    }	
					    
					// Creates a Solver:
						
						new Solver(instance_identifier);
						
					// Closes the code:
						
						System.exit(0);
					
				}catch(Exception e) {
					
					System.out.println("A problem running the code");
					e.printStackTrace();
				} 
		
		}	
	
}
