package main;

import java.io.File;
import java.io.IOException;

import checkers.Checker;
import parameters.GlobalParameters;
import parameters.GlobalParametersReader;

public class Main {

	/**
	 * Checks every solution file of the folder given in the configuration file.
	 * 
	 * @param args optional: path of another configuration file
	 * @throws IOException 
	 */
	public static void main(String[] args) throws IOException {
		
		//1. Read the config file:
		
			GlobalParametersReader.initialize(args.length > 0 ? args[0] : "./config/parametersGlobal.xml");
		
		//2. Reads all the files in the solutions folder:
			
			File[] listOfFiles = new File(GlobalParameters.SOLUTIONS_FOLDER).listFiles();
			if(listOfFiles == null) {
				throw new IOException("Folder not found: "+GlobalParameters.SOLUTIONS_FOLDER);
			}
			new File(GlobalParameters.RESULT_FOLDER).mkdirs();
			
		//3. Checks one by one:
			
			for (int i = 0; i < listOfFiles.length; i++) { 
				if (listOfFiles[i].isFile() && listOfFiles[i].getName().endsWith(".txt")) {
					new Checker(listOfFiles[i].getName());
				}
			}
	}
	
}
